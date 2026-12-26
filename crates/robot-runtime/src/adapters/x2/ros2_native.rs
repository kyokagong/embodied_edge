//! Native Rust ROS 2 (`r2r`) I/O backend for Lingxi X2 (`x2-sdk-server`).
//!
//! Direct `rcl`/`r2r` bindings against AimDK X2 `aimdk_msgs` (matching Q1's native Rust `r2r` architecture):
//! - When `writable == false`, NO ROS 2 publishers or service clients are created.
//! - High-rate 500 Hz topics are drained natively in C/Rust without Python GIL or JSON pipe overhead.
//! - Service calls (`SetMcInputSource`, `SetMcAction`) are polled non-blockingly so a slow RPC never
//!   stalls telemetry ingestion or 50 Hz command publication.
use crate::adapters::x2::state_machine::{
    RawHandGroup, RawHdsState, RawImu, RawJoint, RawJointGroup, RawJointTemp, RawJointTempGroup,
    RawMcState, RawOdometry, RawPmuState, RawPncResponse, RawSmState, RawTaskMasterState,
    RosAction, RosTelemetryFrame, ServiceResult, X2StateMachine,
};
use edge_core::{
    policy_rpc::clock_ns,
    x2::{SpeedBound, SpeedBounds, X2HdsAlert},
    x2_nav::MapWorldPose,
};
use futures::{future::BoxFuture, FutureExt, StreamExt};
use r2r::{
    aimdk_msgs::{msg, srv},
    builtin_interfaces::msg::Time as RosTime,
    geometry_msgs::msg::Pose as RosPose,
    nav_msgs::msg::Odometry as RosOdometry,
    sensor_msgs::msg::Imu as RosImu,
    std_msgs::msg::String as RosString,
    QosProfile,
};
use serde_json::json;
use std::{
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{Receiver, Sender},
        Arc, Mutex,
    },
    thread,
    time::{Duration, SystemTime, UNIX_EPOCH},
};

fn now_mono_ms() -> u64 {
    clock_ns().unwrap_or(0) / 1_000_000
}

fn safe_f64(v: f64, default: f64) -> f64 {
    if v.is_finite() {
        v
    } else {
        default
    }
}

fn ros_wall_stamp() -> RosTime {
    let ns = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    RosTime {
        sec: (ns / 1_000_000_000) as i32,
        nanosec: (ns % 1_000_000_000) as u32,
    }
}

fn convert_joint_array(ts: u64, m: msg::JointStateArray) -> RawJointGroup {
    RawJointGroup {
        received_mono_ms: ts,
        joints: m
            .joints
            .into_iter()
            .map(|j| RawJoint {
                name: j.name,
                position: safe_f64(j.position, 0.0),
                velocity: safe_f64(j.velocity, 0.0),
                effort: safe_f64(j.effort, 0.0),
                error_code: j.error_code as i32,
                state: None,
            })
            .collect(),
    }
}

fn convert_hand_array(ts: u64, m: msg::HandStateArray) -> RawHandGroup {
    let conv = |items: Vec<msg::HandState>| -> Vec<RawJoint> {
        items
            .into_iter()
            .map(|h| RawJoint {
                name: h.name,
                position: safe_f64(h.position, 0.0),
                velocity: safe_f64(h.velocity, 0.0),
                effort: safe_f64(h.effort, 0.0),
                error_code: h.faultcode,
                state: Some(h.state),
            })
            .collect()
    };
    RawHandGroup {
        received_mono_ms: ts,
        left_hand_type: m.left_hand_type.value,
        right_hand_type: m.right_hand_type.value,
        left_hands: conv(m.left_hands),
        right_hands: conv(m.right_hands),
    }
}

fn convert_imu(ts: u64, m: RosImu) -> RawImu {
    RawImu {
        received_mono_ms: ts,
        ori_xyzw: [
            safe_f64(m.orientation.x, 0.0),
            safe_f64(m.orientation.y, 0.0),
            safe_f64(m.orientation.z, 0.0),
            safe_f64(m.orientation.w, 1.0),
        ],
        angular_vel: [
            safe_f64(m.angular_velocity.x, 0.0),
            safe_f64(m.angular_velocity.y, 0.0),
            safe_f64(m.angular_velocity.z, 0.0),
        ],
        linear_acc: [
            safe_f64(m.linear_acceleration.x, 0.0),
            safe_f64(m.linear_acceleration.y, 0.0),
            safe_f64(m.linear_acceleration.z, 0.0),
        ],
    }
}

fn convert_mc(ts: u64, m: msg::McCommonState) -> RawMcState {
    let sp = m.speed_status;
    RawMcState {
        received_mono_ms: ts,
        action_desc: m.action_info.action_desc,
        action_status: m.action_info.status.value,
        fsm_state: m.fsm_state.current_state,
        body_status: m.body_status.value,
        input_source_name: m.input_source.name,
        input_source_priority: m.input_source.priority.max(0) as u32,
        input_source_timeout_ms: m.input_source.timeout.max(0) as u32,
        left_hand_status: m.runtime_model.left_hand_status.value,
        right_hand_status: m.runtime_model.right_hand_status.value,
        speed_mode: sp.speed_mode.value,
        speed_bounds: Some(SpeedBounds {
            forward: SpeedBound {
                min: safe_f64(sp.forward_bounds.min_value, -1.0),
                max: safe_f64(sp.forward_bounds.max_value, 0.8),
            },
            lateral: SpeedBound {
                min: safe_f64(sp.lateral_bounds.min_value, -1.0),
                max: safe_f64(sp.lateral_bounds.max_value, 1.0),
            },
            angular: SpeedBound {
                min: safe_f64(sp.angular_bounds.min_value, -1.0),
                max: safe_f64(sp.angular_bounds.max_value, 1.0),
            },
        }),
    }
}

fn convert_temp_array(ts: u64, m: msg::JointNoRealTimeStateArray) -> RawJointTempGroup {
    RawJointTempGroup {
        received_mono_ms: ts,
        joints: m
            .joints
            .into_iter()
            .map(|j| RawJointTemp {
                name: j.name,
                motor_temp: j.motor_temp,
                board_temp: j.board_temp,
                mcu_temp: j.mcu_temp,
                vbus: j.vbus,
            })
            .collect(),
    }
}

fn quat_to_yaw(x: f64, y: f64, z: f64, w: f64) -> f64 {
    let siny = 2.0 * (w * z + x * y);
    let cosy = 1.0 - 2.0 * (y * y + z * z);
    siny.atan2(cosy)
}

fn convert_odom(ts: u64, m: RosOdometry) -> RawOdometry {
    let p = m.pose.pose.position;
    let q = m.pose.pose.orientation;
    RawOdometry {
        received_mono_ms: ts,
        pose: MapWorldPose {
            x_m: safe_f64(p.x, 0.0),
            y_m: safe_f64(p.y, 0.0),
            z_m: safe_f64(p.z, 0.0),
            yaw_rad: quat_to_yaw(
                safe_f64(q.x, 0.0),
                safe_f64(q.y, 0.0),
                safe_f64(q.z, 0.0),
                safe_f64(q.w, 1.0),
            ),
        },
    }
}

/// Non-blocking state machine for bounded retries on AimDK ROS 2 services.
enum PendingRpc {
    RegisterSource {
        req_id: u64,
        name: String,
        priority: u32,
        timeout_ms: u32,
        phase_enable: bool,
        attempts_left: u8,
        sent_at_ms: u64,
        last_code: i64,
        last_msg: String,
        fut: Option<BoxFuture<'static, Result<srv::SetMcInputSource::Response, r2r::Error>>>,
    },
    SetSourceEnabled {
        req_id: u64,
        name: String,
        priority: u32,
        timeout_ms: u32,
        enable: bool,
        attempts_left: u8,
        sent_at_ms: u64,
        fut: Option<BoxFuture<'static, Result<srv::SetMcInputSource::Response, r2r::Error>>>,
    },
    SetMcAction {
        req_id: u64,
        source: String,
        action_desc: String,
        attempts_left: u8,
        sent_at_ms: u64,
        fut: Option<BoxFuture<'static, Result<srv::SetMcAction::Response, r2r::Error>>>,
    },
    QueryStoredMap {
        req_id: u64,
        map_name: String,
        attempts_left: u8,
        sent_at_ms: u64,
        fut: Option<BoxFuture<'static, Result<srv::GetStoredMapByName::Response, r2r::Error>>>,
    },
}

pub struct NativeRosHandle {
    pub action_tx: Sender<RosAction>,
    stop: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
}

impl NativeRosHandle {
    pub fn stop_and_join(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}

impl Drop for NativeRosHandle {
    fn drop(&mut self) {
        self.stop_and_join();
    }
}

pub fn spawn_native_ros(
    writable: bool,
    sm: Arc<Mutex<X2StateMachine>>,
    on_service_res: Arc<dyn Fn(ServiceResult, u64) + Send + Sync + 'static>,
) -> Result<NativeRosHandle, String> {
    let (action_tx, action_rx) = std::sync::mpsc::channel::<RosAction>();
    let (ready_tx, ready_rx) = std::sync::mpsc::sync_channel::<Result<(), String>>(1);
    let stop = Arc::new(AtomicBool::new(false));
    let stop_w = stop.clone();

    let worker = thread::Builder::new()
        .name("x2-ros2-native".into())
        .spawn(move || {
            if let Err(err) = run_worker(writable, sm, action_rx, stop_w, ready_tx.clone(), on_service_res) {
                let _ = ready_tx.send(Err(err.clone()));
                eprintln!("x2_ros2_native fatal error: {err}");
            }
        })
        .map_err(|e| format!("x2_ros2_native_spawn: {e}"))?;

    match ready_rx.recv_timeout(Duration::from_secs(10)) {
        Ok(Ok(())) => Ok(NativeRosHandle {
            action_tx,
            stop,
            worker: Some(worker),
        }),
        Ok(Err(e)) => {
            stop.store(true, Ordering::Release);
            let _ = worker.join();
            Err(e)
        }
        Err(_) => {
            stop.store(true, Ordering::Release);
            let _ = worker.join();
            Err("x2_ros2_native_init_timeout".into())
        }
    }
}

fn make_input_source_req(
    name: &str,
    priority: u32,
    timeout_ms: u32,
    action_val: i32,
) -> srv::SetMcInputSource::Request {
    let mut req = srv::SetMcInputSource::Request::default();
    req.request.header.stamp = ros_wall_stamp();
    req.action.value = action_val;
    req.input_source.name = name.to_string();
    req.input_source.priority = priority as i32;
    req.input_source.timeout = timeout_ms as i32;
    req
}

fn make_set_action_req(source: &str, action_desc: &str) -> srv::SetMcAction::Request {
    let mut req = srv::SetMcAction::Request::default();
    req.header.stamp = ros_wall_stamp();
    req.source = source.to_string();
    req.command.action_desc = action_desc.to_string();
    req
}

fn run_worker(
    writable: bool,
    sm: Arc<Mutex<X2StateMachine>>,
    action_rx: Receiver<RosAction>,
    stop: Arc<AtomicBool>,
    ready_tx: std::sync::mpsc::SyncSender<Result<(), String>>,
    on_service_res: Arc<dyn Fn(ServiceResult, u64) + Send + Sync + 'static>,
) -> Result<(), String> {
    let err = |e: r2r::Error| format!("r2r:{e}");
    let ctx = r2r::Context::create().map_err(err)?;
    let mut node = r2r::Node::create(ctx, "embodied_x2_ros_native", "").map_err(err)?;

    let qos_fast = QosProfile::default()
        .keep_last(1)
        .best_effort()
        .transient_local();
    let qos_state = QosProfile::default()
        .keep_last(2)
        .best_effort()
        .transient_local();

    let mut sub_arm = node
        .subscribe::<msg::JointStateArray>("/aima/hal/joint/arm/state", qos_fast.clone())
        .map_err(err)?;
    let mut sub_leg = node
        .subscribe::<msg::JointStateArray>("/aima/hal/joint/leg/state", qos_fast.clone())
        .map_err(err)?;
    let mut sub_waist = node
        .subscribe::<msg::JointStateArray>("/aima/hal/joint/waist/state", qos_fast.clone())
        .map_err(err)?;
    let mut sub_head = node
        .subscribe::<msg::JointStateArray>("/aima/hal/joint/head/state", qos_fast.clone())
        .map_err(err)?;
    let mut sub_hand = node
        .subscribe::<msg::HandStateArray>("/aima/hal/joint/hand/state", qos_state.clone())
        .map_err(err)?;
    let mut sub_imu_torso = node
        .subscribe::<RosImu>("/aima/hal/imu/torso/state", qos_fast.clone())
        .map_err(err)?;
    let mut sub_imu_chest = node
        .subscribe::<RosImu>("/aima/hal/imu/chest/state", qos_fast)
        .map_err(err)?;
    let mut sub_mc = node
        .subscribe::<msg::McCommonState>("/aima/mc/common/state", qos_state.clone())
        .map_err(err)?;
    let mut sub_sm = node
        .subscribe::<msg::SmSystemState>("/aima/sm/system_state", qos_state.clone())
        .map_err(err)?;
    let mut sub_pmu = node
        .subscribe::<msg::PmuState>("/aima/hal/pmu/state", qos_state.clone())
        .map_err(err)?;
    let mut sub_hds = node
        .subscribe::<msg::AlertCodeArray>("/aima/hds/alert_code_list", qos_state.clone())
        .map_err(err)?;
    let mut sub_temp_ddcu = node
        .subscribe::<msg::JointNoRealTimeStateArray>(
            "/aima/hal/joint/norealtime/ddcu_joint/state",
            qos_state.clone(),
        )
        .map_err(err)?;
    let mut sub_temp_udcu = node
        .subscribe::<msg::JointNoRealTimeStateArray>(
            "/aima/hal/joint/norealtime/udcu_joint/state",
            qos_state.clone(),
        )
        .map_err(err)?;

    // Read-only SLAM / TaskMaster / PNC subscriptions (always safe in read-only mode)
    let qos_volatile = QosProfile::default()
        .keep_last(2)
        .best_effort()
        .volatile();
    let mut sub_task_master = node
        .subscribe::<msg::TaskMasterState>("/task_master/state", qos_state)
        .map_err(err)?;
    let mut sub_lidar_odom = node
        .subscribe::<RosOdometry>("/slam/lidar_odom", qos_volatile.clone())
        .map_err(err)?;
    let mut sub_mapping_odom = node
        .subscribe::<RosOdometry>("/slam/mapping/odometry", qos_volatile.clone())
        .map_err(err)?;
    let mut sub_pnc_resp = node
        .subscribe::<msg::PncTaskResponse>("/aima/pnc/pnc_task_response", qos_volatile)
        .map_err(err)?;
    let cli_get_stored_map = node
        .create_client::<srv::GetStoredMapByName::Service>(
            "/aimdk_5Fmsgs/srv/GetStoredMapByName",
            QosProfile::default(),
        )
        .map_err(err)?;

    // Writers & write service clients are ONLY instantiated when writable == true.
    let (pub_vel, pub_upper, pub_pnc, pub_integrated_cmd, pub_reloc_pose, cli_input_source, cli_set_action) =
        if writable {
            let qos_pub = QosProfile::default()
                .keep_last(5)
                .best_effort()
                .volatile();
            let qos_pnc = QosProfile::default()
                .keep_last(10)
                .best_effort()
                .volatile();
            let qos_integrated = QosProfile::default()
                .keep_last(10)
                .reliable()
                .transient_local();
            let qos_srv = QosProfile::default();
            (
                Some(
                    node.create_publisher::<msg::McLocomotionVelocity>(
                        "/aima/mc/locomotion/velocity",
                        qos_pub.clone(),
                    )
                    .map_err(err)?,
                ),
                Some(
                    node.create_publisher::<msg::UpperBodyCommandArray>(
                        "/mc/upper_body_command",
                        qos_pub.clone(),
                    )
                    .map_err(err)?,
                ),
                Some(
                    node.create_publisher::<msg::PncTaskRequest>("/aima/te/pnc_task_request", qos_pnc)
                        .map_err(err)?,
                ),
                Some(
                    node.create_publisher::<RosString>("/integrated_command", qos_integrated)
                        .map_err(err)?,
                ),
                Some(
                    node.create_publisher::<RosPose>("/relocalization_pose", qos_pub)
                        .map_err(err)?,
                ),
                Some(
                    node.create_client::<srv::SetMcInputSource::Service>(
                        "/aimdk_5Fmsgs/srv/SetMcInputSource",
                        qos_srv.clone(),
                    )
                    .map_err(err)?,
                ),
                Some(
                    node.create_client::<srv::SetMcAction::Service>(
                        "/aimdk_5Fmsgs/srv/SetMcAction",
                        qos_srv,
                    )
                    .map_err(err)?,
                ),
            )
        } else {
            (None, None, None, None, None, None, None)
        };

    let _ = ready_tx.send(Ok(()));

    let mut vel_seq: u32 = 0;
    let mut upper_seq: u32 = 0;
    let mut latest = RosTelemetryFrame::default();
    let mut any_rx = false;
    let mut dirty = false;
    let mut last_push_ms: u64 = 0;
    let mut pending_rpcs: Vec<PendingRpc> = Vec::new();
    const RPC_STEP_TIMEOUT_MS: u64 = 300;

    while !stop.load(Ordering::Acquire) {
        // Native C rcl_wait: pace at ~100 Hz (10 ms) with brief zero-wait drain to keep
        // 500 Hz topics fresh (<15 ms age) at very low CPU (~5% instead of busy-spinning).
        node.spin_once(Duration::from_millis(2));
        for _ in 0..3 {
            node.spin_once(Duration::ZERO);
        }

        let now_ms = now_mono_ms();

        macro_rules! drain_latest {
            ($sub:expr) => {{
                let mut last = None;
                for _ in 0..128 {
                    match $sub.next().now_or_never() {
                        Some(Some(m)) => last = Some(m),
                        _ => break,
                    }
                }
                last
            }};
        }

        if let Some(m) = drain_latest!(sub_arm) {
            latest.arm = Some(convert_joint_array(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_leg) {
            latest.leg = Some(convert_joint_array(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_waist) {
            latest.waist = Some(convert_joint_array(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_head) {
            latest.head = Some(convert_joint_array(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_hand) {
            latest.hand = Some(convert_hand_array(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_imu_torso) {
            latest.imu_torso = Some(convert_imu(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_imu_chest) {
            latest.imu_chest = Some(convert_imu(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_mc) {
            latest.mc = Some(convert_mc(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_sm) {
            latest.sm = Some(RawSmState {
                received_mono_ms: now_ms,
                cur_state: m.cur_state,
                cur_status: m.cur_status.value as i32,
            });
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_pmu) {
            latest.pmu = Some(RawPmuState {
                received_mono_ms: now_ms,
                battery_pct: Some(m.battery_remaining_capacity_percentage),
                battery_voltage: Some(safe_f64(m.battery_voltage, 0.0)),
                battery_current: Some(safe_f64(m.battery_current, 0.0)),
                battery_temp: Some(safe_f64(m.battery_temperature, 0.0)),
                pmu_temp: Some(safe_f64(m.pmu_temperature, 0.0)),
                orin_voltage: Some(safe_f64(m.orin_voltage, 0.0)),
                orin_current: Some(safe_f64(m.orin_current, 0.0)),
            });
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_hds) {
            latest.hds = Some(RawHdsState {
                received_mono_ms: now_ms,
                alerts: m
                    .list
                    .into_iter()
                    .map(|a| X2HdsAlert {
                        code: a.code,
                        timestamp: a.timestamp,
                        first_timestamp: a.first_timestamp,
                    })
                    .collect(),
            });
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_temp_ddcu) {
            latest.temp_ddcu = Some(convert_temp_array(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_temp_udcu) {
            latest.temp_udcu = Some(convert_temp_array(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_task_master) {
            latest.task_master = Some(RawTaskMasterState {
                received_mono_ms: now_ms,
                main_state: m.main_state,
                sub_state: m.sub_state,
                slam_state: m.slam_state,
                loc_map_id: m.loc_map_id,
                loc_map_name: m.loc_map_name,
            });
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_lidar_odom) {
            latest.lidar_odom = Some(convert_odom(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_mapping_odom) {
            latest.mapping_odom = Some(convert_odom(now_ms, m));
            any_rx = true;
            dirty = true;
        }
        if let Some(m) = drain_latest!(sub_pnc_resp) {
            latest.pnc_response = Some(RawPncResponse {
                received_mono_ms: now_ms,
                task_type: m.task_type,
                task_id: m.task_id,
                map_id: m.map_id,
                task_status: m.task_status,
            });
            any_rx = true;
            dirty = true;
        }

        // Push fresh telemetry directly into state machine at ~50 Hz (zero JSON overhead)
        if any_rx && (dirty || now_ms.saturating_sub(last_push_ms) >= 50) && now_ms.saturating_sub(last_push_ms) >= 20 {
            sm.lock().unwrap().update_telemetry(latest.clone(), now_ms);
            dirty = false;
            last_push_ms = now_ms;
        }
        // Sleep briefly when idle on actions/RPCs so we don't busy-spin on 500 Hz wakeups
        if pending_rpcs.is_empty() {
            thread::sleep(Duration::from_millis(8));
        }

        // Dispatch outbound actions from 50 Hz control thread and IPC handler
        while let Ok(action) = action_rx.try_recv() {
            if let RosAction::QueryStoredMap { req_id, map_name } = action {
                let mut req = srv::GetStoredMapByName::Request::default();
                req.header.stamp = ros_wall_stamp();
                req.map_name = map_name.clone();
                let fut = cli_get_stored_map.request(&req).ok().map(|f| f.boxed());
                pending_rpcs.push(PendingRpc::QueryStoredMap {
                    req_id,
                    map_name,
                    attempts_left: 5,
                    sent_at_ms: now_ms,
                    fut,
                });
                continue;
            }
            if !writable {
                continue;
            }
            match action {
                RosAction::PubVelocity {
                    source,
                    forward_velocity,
                    lateral_velocity,
                    angular_velocity,
                } => {
                    if let Some(p) = &pub_vel {
                        let mut m = msg::McLocomotionVelocity::default();
                        m.header.stamp = ros_wall_stamp();
                        m.header.sequence = vel_seq;
                        vel_seq = vel_seq.wrapping_add(1);
                        m.source = source;
                        m.forward_velocity = forward_velocity;
                        m.lateral_velocity = lateral_velocity;
                        m.angular_velocity = angular_velocity;
                        let _ = p.publish(&m);
                    }
                }
                RosAction::PubUpperBody {
                    source,
                    hand_sub_mode,
                    head_pos,
                    arm_pos,
                    hand_pos,
                } => {
                    if let Some(p) = &pub_upper {
                        let mut m = msg::UpperBodyCommandArray::default();
                        m.header.stamp = ros_wall_stamp();
                        m.header.frame_id = "mc_upper_body".into();
                        m.header.sequence = upper_seq;
                        upper_seq = upper_seq.wrapping_add(1);
                        m.source = source;
                        m.hand_sub_mode = hand_sub_mode;
                        m.head_pos = head_pos.to_vec();
                        m.arm_pos = arm_pos.to_vec();
                        m.hand_pos = hand_pos;
                        let _ = p.publish(&m);
                    }
                }
                RosAction::PubIntegratedCommand { data } => {
                    if let Some(p) = &pub_integrated_cmd {
                        let _ = p.publish(&RosString { data });
                    }
                }
                RosAction::PubRelocalizationPose { u, v, yaw_rad } => {
                    if let Some(p) = &pub_reloc_pose {
                        let mut pose = RosPose::default();
                        pose.position.x = u;
                        pose.position.y = v;
                        pose.position.z = 0.0;
                        let half = yaw_rad * 0.5;
                        pose.orientation.z = half.sin();
                        pose.orientation.w = half.cos();
                        let _ = p.publish(&pose);
                    }
                }
                RosAction::PubPncTaskRequest {
                    task_type,
                    task_request,
                    pnc_mode,
                    task_id,
                    map_id,
                    target,
                    radius_m,
                    max_forward_speed,
                } => {
                    if let Some(p) = &pub_pnc {
                        let stamp = ros_wall_stamp();
                        let mut m = msg::PncTaskRequest::default();
                        m.header.stamp = stamp.clone();
                        m.header.meas_stamp = stamp.clone();
                        m.header.frame_id = "map".into();
                        m.task_type = task_type;
                        m.task_request = task_request;
                        m.pnc_mode = pnc_mode;
                        m.task_id = task_id;
                        m.map_id = map_id;
                        m.target_pose_radius = radius_m;
                        m.max_forward_speed = max_forward_speed;
                        m.target_pose.header.stamp = stamp;
                        m.target_pose.header.frame_id = "map".into();
                        m.target_pose.pose.position.x = target.x_m;
                        m.target_pose.pose.position.y = target.y_m;
                        m.target_pose.pose.position.z = target.z_m;
                        let half = target.yaw_rad * 0.5;
                        m.target_pose.pose.orientation.z = half.sin();
                        m.target_pose.pose.orientation.w = half.cos();
                        let _ = p.publish(&m);
                    }
                }
                RosAction::RegisterInputSource {
                    req_id,
                    name,
                    priority,
                    timeout_ms,
                } => {
                    if let Some(cli) = &cli_input_source {
                        let req = make_input_source_req(
                            &name,
                            priority,
                            timeout_ms,
                            msg::McInputAction::INPUTACTION_ADD as i32,
                        );
                        let fut = cli.request(&req).ok().map(|f| f.boxed());
                        pending_rpcs.push(PendingRpc::RegisterSource {
                            req_id,
                            name,
                            priority,
                            timeout_ms,
                            phase_enable: false,
                            attempts_left: 6,
                            sent_at_ms: now_ms,
                            last_code: -1,
                            last_msg: String::new(),
                            fut,
                        });
                    }
                }
                RosAction::SetInputSourceEnabled {
                    req_id,
                    name,
                    priority,
                    timeout_ms,
                    enable,
                } => {
                    if let Some(cli) = &cli_input_source {
                        let act = if enable {
                            msg::McInputAction::INPUTACTION_ENABLE as i32
                        } else {
                            msg::McInputAction::INPUTACTION_DISABLE as i32
                        };
                        let req = make_input_source_req(&name, priority, timeout_ms, act);
                        let fut = cli.request(&req).ok().map(|f| f.boxed());
                        pending_rpcs.push(PendingRpc::SetSourceEnabled {
                            req_id,
                            name,
                            priority,
                            timeout_ms,
                            enable,
                            attempts_left: 5,
                            sent_at_ms: now_ms,
                            fut,
                        });
                    }
                }
                RosAction::SetMcAction {
                    req_id,
                    source,
                    action_desc,
                } => {
                    if let Some(cli) = &cli_set_action {
                        let req = make_set_action_req(&source, &action_desc);
                        let fut = cli.request(&req).ok().map(|f| f.boxed());
                        pending_rpcs.push(PendingRpc::SetMcAction {
                            req_id,
                            source,
                            action_desc,
                            attempts_left: 8,
                            sent_at_ms: now_ms,
                            fut,
                        });
                    }
                }
                RosAction::QueryStoredMap { .. } => {}
            }
        }

        // Poll pending non-blocking ROS 2 service RPCs
        let mut idx = 0;
        while idx < pending_rpcs.len() {
            let mut finished: Option<ServiceResult> = None;
            match &mut pending_rpcs[idx] {
                PendingRpc::RegisterSource {
                    req_id,
                    name,
                    priority,
                    timeout_ms,
                    phase_enable,
                    attempts_left,
                    sent_at_ms,
                    last_code,
                    last_msg,
                    fut,
                } => {
                    let polled = fut.as_mut().and_then(|f| f.as_mut().now_or_never());
                    match polled {
                        Some(Ok(resp)) => {
                            let code = resp.response.header.code;
                            if code == 0 {
                                finished = Some(ServiceResult {
                                    op: "register_input_source".into(),
                                    req_id: *req_id,
                                    ok: true,
                                    code: 0,
                                    status: 1,
                                    message: if *phase_enable { "enabled" } else { "added" }.into(),
                                    payload: None,
                                });
                            } else if !*phase_enable {
                                // ADD returned non-zero (e.g. already added); fall back to ENABLE
                                *phase_enable = true;
                                *attempts_left = 6;
                                *last_code = code;
                                *sent_at_ms = now_ms;
                                let req = make_input_source_req(
                                    name,
                                    *priority,
                                    *timeout_ms,
                                    msg::McInputAction::INPUTACTION_ENABLE as i32,
                                );
                                *fut = cli_input_source
                                    .as_ref()
                                    .and_then(|c| c.request(&req).ok())
                                    .map(|f| f.boxed());
                            } else {
                                finished = Some(ServiceResult {
                                    op: "register_input_source".into(),
                                    req_id: *req_id,
                                    ok: false,
                                    code,
                                    status: 2,
                                    message: "register_input_source_failed".into(),
                                    payload: None,
                                });
                            }
                        }
                        Some(Err(e)) => {
                            *last_msg = e.to_string();
                            *fut = None;
                        }
                        None => {
                            if fut.is_none() || now_ms.saturating_sub(*sent_at_ms) >= RPC_STEP_TIMEOUT_MS {
                                if *attempts_left > 1 {
                                    *attempts_left -= 1;
                                    *sent_at_ms = now_ms;
                                    let act_val = if *phase_enable {
                                        msg::McInputAction::INPUTACTION_ENABLE as i32
                                    } else {
                                        msg::McInputAction::INPUTACTION_ADD as i32
                                    };
                                    let req = make_input_source_req(name, *priority, *timeout_ms, act_val);
                                    *fut = cli_input_source
                                        .as_ref()
                                        .and_then(|c| c.request(&req).ok())
                                        .map(|f| f.boxed());
                                } else if !*phase_enable {
                                    *phase_enable = true;
                                    *attempts_left = 6;
                                    *sent_at_ms = now_ms;
                                    let req = make_input_source_req(
                                        name,
                                        *priority,
                                        *timeout_ms,
                                        msg::McInputAction::INPUTACTION_ENABLE as i32,
                                    );
                                    *fut = cli_input_source
                                        .as_ref()
                                        .and_then(|c| c.request(&req).ok())
                                        .map(|f| f.boxed());
                                } else {
                                    finished = Some(ServiceResult {
                                        op: "register_input_source".into(),
                                        req_id: *req_id,
                                        ok: false,
                                        code: *last_code,
                                        status: 2,
                                        message: if last_msg.is_empty() {
                                            "service_timeout".into()
                                        } else {
                                            last_msg.clone()
                                        },
                                        payload: None,
                                    });
                                }
                            }
                        }
                    }
                }
                PendingRpc::SetSourceEnabled {
                    req_id,
                    name,
                    priority,
                    timeout_ms,
                    enable,
                    attempts_left,
                    sent_at_ms,
                    fut,
                } => {
                    let polled = fut.as_mut().and_then(|f| f.as_mut().now_or_never());
                    match polled {
                        Some(Ok(resp)) => {
                            let code = resp.response.header.code;
                            finished = Some(ServiceResult {
                                op: "set_input_source_enabled".into(),
                                req_id: *req_id,
                                ok: code == 0,
                                code,
                                status: if code == 0 { 1 } else { 2 },
                                message: if *enable { "enabled" } else { "disabled" }.into(),
                                payload: None,
                            });
                        }
                        Some(Err(_)) => *fut = None,
                        None => {
                            if fut.is_none() || now_ms.saturating_sub(*sent_at_ms) >= RPC_STEP_TIMEOUT_MS {
                                if *attempts_left > 1 {
                                    *attempts_left -= 1;
                                    *sent_at_ms = now_ms;
                                    let act = if *enable {
                                        msg::McInputAction::INPUTACTION_ENABLE as i32
                                    } else {
                                        msg::McInputAction::INPUTACTION_DISABLE as i32
                                    };
                                    let req = make_input_source_req(name, *priority, *timeout_ms, act);
                                    *fut = cli_input_source
                                        .as_ref()
                                        .and_then(|c| c.request(&req).ok())
                                        .map(|f| f.boxed());
                                } else {
                                    finished = Some(ServiceResult {
                                        op: "set_input_source_enabled".into(),
                                        req_id: *req_id,
                                        ok: false,
                                        code: -1,
                                        status: 4,
                                        message: "service_timeout".into(),
                                        payload: None,
                                    });
                                }
                            }
                        }
                    }
                }
                PendingRpc::SetMcAction {
                    req_id,
                    source,
                    action_desc,
                    attempts_left,
                    sent_at_ms,
                    fut,
                } => {
                    let polled = fut.as_mut().and_then(|f| f.as_mut().now_or_never());
                    match polled {
                        Some(Ok(resp)) => {
                            let code = resp.response.header.code;
                            let status = resp.response.status.value;
                            let ok = code == 0 && status == 1;
                            finished = Some(ServiceResult {
                                op: "set_mc_action".into(),
                                req_id: *req_id,
                                ok,
                                code,
                                status,
                                message: resp.response.message,
                                payload: None,
                            });
                        }
                        Some(Err(_)) => {
                            *fut = None;
                        }
                        None => {
                            if fut.is_none() || now_ms.saturating_sub(*sent_at_ms) >= RPC_STEP_TIMEOUT_MS {
                                if *attempts_left > 1 {
                                    *attempts_left -= 1;
                                    *sent_at_ms = now_ms;
                                    let req = make_set_action_req(source, action_desc);
                                    *fut = cli_set_action
                                        .as_ref()
                                        .and_then(|c| c.request(&req).ok())
                                        .map(|f| f.boxed());
                                } else {
                                    finished = Some(ServiceResult {
                                        op: "set_mc_action".into(),
                                        req_id: *req_id,
                                        ok: false,
                                        code: -1,
                                        status: 4,
                                        message: "service_timeout".into(),
                                        payload: None,
                                    });
                                }
                            }
                        }
                    }
                }
                PendingRpc::QueryStoredMap {
                    req_id,
                    map_name,
                    attempts_left,
                    sent_at_ms,
                    fut,
                } => {
                    let polled = fut.as_mut().and_then(|f| f.as_mut().now_or_never());
                    match polled {
                        Some(Ok(resp)) => {
                            let ok = resp.code == 0;
                            let payload = json!({
                                "code": resp.code,
                                "map_id": resp.map_id,
                                "map_name": map_name,
                                "map_version": resp.map_version,
                                "map_path": resp.map_path,
                                "resolution": resp.map_info.resolution,
                                "width": resp.map_info.width,
                                "height": resp.map_info.height,
                                "navi_points_count": resp.navi_points.len(),
                                "qr_points_count": resp.qr_points.len(),
                                "regions_count": resp.regions.len(),
                            });
                            finished = Some(ServiceResult {
                                op: "query_stored_map".into(),
                                req_id: *req_id,
                                ok,
                                code: resp.code as i64,
                                status: if ok { 1 } else { 2 },
                                message: if ok { "ok".into() } else { format!("code={}", resp.code) },
                                payload: Some(payload),
                            });
                        }
                        Some(Err(_)) => *fut = None,
                        None => {
                            if fut.is_none() || now_ms.saturating_sub(*sent_at_ms) >= 1500 {
                                if *attempts_left > 1 {
                                    *attempts_left -= 1;
                                    *sent_at_ms = now_ms;
                                    let mut req = srv::GetStoredMapByName::Request::default();
                                    req.header.stamp = ros_wall_stamp();
                                    req.map_name = map_name.clone();
                                    *fut = cli_get_stored_map.request(&req).ok().map(|f| f.boxed());
                                } else {
                                    finished = Some(ServiceResult {
                                        op: "query_stored_map".into(),
                                        req_id: *req_id,
                                        ok: false,
                                        code: -1,
                                        status: 4,
                                        message: "service_timeout".into(),
                                        payload: None,
                                    });
                                }
                            }
                        }
                    }
                }
            }

            if let Some(res) = finished {
                pending_rpcs.remove(idx);
                on_service_res(res, now_ms);
            } else {
                idx += 1;
            }
        }
    }

    Ok(())
}
