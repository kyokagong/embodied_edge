use crate::audit::recorder::AuditRecorder;
use crate::executor::control_core_client::ControlCoreClient;
use crate::memory::store::ContextMemoryStore;
use crate::runtime::agent_loop::compute_x2_tcp_base_m_with_offset;
use crate::runtime::events::{now_unix_ms, UiEvent};
use crate::skills::registry::SkillRegistry;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use tokio::sync::{broadcast, RwLock};

/// Latest 3D localization anchor persisted across steps of a manipulation turn.
/// Shared identically by both `ClassicAgentLoop` and `DuplexSessionRunner`.
#[derive(Clone, Debug)]
pub struct LocalizationAnchor {
    pub target_base_m: [f64; 3],
    pub source: String,
    pub arm: Option<String>,
    pub summary: String,
    pub conflict_warning: Option<String>,
    pub support_surface_z_m: Option<f64>,
    pub object_extents_m: Option<[f64; 3]>,
    pub side_grasp_z_band_m: Option<[f64; 2]>,
    pub visible_3d_bounds_m: Option<Value>,
    pub inferred_3d_box_m: Option<Value>,
    pub grasp_hints: Option<Value>,
}

/// Shared per-turn manipulation/navigation domain state:
/// - Tracks active arm, observer arm, and 3D localization anchor
/// - Auto-populates `support_z_m` and `object_extents_m` on `x2_ik_run_grasp`
/// - Enforces non-executed consecutive failure circuit breaker
/// - Builds compact real-time telemetry snapshots for `video-agent-gateway` `tool.result.telemetry`
#[derive(Clone, Debug, Default)]
pub struct TurnDomainCore {
    pub last_active_arm: Option<String>,
    pub active_observer_arm: Option<String>,
    pub last_locate_anchor: Option<LocalizationAnchor>,
    pub last_failed_tool: Option<String>,
    pub consecutive_tool_fails: u32,
}

impl TurnDomainCore {
    pub fn reset_turn(&mut self) {
        self.last_locate_anchor = None;
        self.last_failed_tool = None;
        self.consecutive_tool_fails = 0;
    }

    pub fn reset_all(&mut self) {
        self.reset_turn();
        self.last_active_arm = None;
        self.active_observer_arm = None;
    }

    /// Update active arm tracking and auto-populate `support_z_m` / `object_extents_m`
    /// when calling `x2_ik_run_grasp` based on the latest 3D localization anchor.
    pub fn prepare_tool_call(&mut self, tool_name: &str, tool_args: &mut Value) {
        if let Some(arm) = tool_args["arm"]
            .as_str()
            .or_else(|| tool_args["active_arm"].as_str())
            .filter(|a| *a == "left" || *a == "right")
        {
            self.last_active_arm = Some(arm.to_string());
        } else if tool_args["left_claw"].is_number() && !tool_args["right_claw"].is_number() {
            self.last_active_arm = Some("left".into());
        } else if tool_args["right_claw"].is_number() && !tool_args["left_claw"].is_number() {
            self.last_active_arm = Some("right".into());
        }

        if tool_name == "x2_ik_run_grasp" {
            if let (Some(anc), Some(obj)) =
                (self.last_locate_anchor.as_ref(), tool_args.as_object_mut())
            {
                let stage_s = obj.get("stage").and_then(|v| v.as_str()).unwrap_or("full");
                if stage_s != "close_lift" {
                    if !obj.contains_key("support_z_m") {
                        if let Some(sz) = anc.support_surface_z_m {
                            obj.insert("support_z_m".into(), json!(sz));
                        }
                    }
                    if !obj.contains_key("object_extents_m") {
                        if let Some(ex) = anc.object_extents_m {
                            obj.insert("object_extents_m".into(), json!(ex));
                        }
                    }
                }
            }
        }
    }

    /// Classify tool into a motion phase hint for the 1-3 Hz adaptive duplex frame feeder.
    pub fn is_locomotion_tool(tool_name: &str) -> bool {
        matches!(
            tool_name,
            "x2_base_move_relative"
                | "x2_approach_target"
                | "x2_locomotion_move"
                | "x2_navigate_to_pose"
                | "x2_navigate_to_object"
                | "x2_start_explore_mapping"
        )
    }

    pub fn is_manipulation_tool(tool_name: &str) -> bool {
        matches!(
            tool_name,
            "x2_ik_run_grasp"
                | "x2_ik_run_place"
                | "x2_arm_reach_pose"
                | "x2_upper_body_preset"
                | "x2_arm_gesture"
                | "x2_hand_claw_control"
                | "x2_aim_observer_arm"
                | "x2_reset_neutral_stand"
        )
    }

    /// Process a completed tool result payload: update 3D anchors, observer state,
    /// base-move invalidation, and stuck-tool circuit breaker (`_agent_loop_guard`).
    pub fn process_action_result(
        &mut self,
        payload: &Value,
        max_consecutive_fails: u32,
        audit: &AuditRecorder,
        ui_tx: &broadcast::Sender<UiEvent>,
    ) -> Value {
        let mut enriched = payload.clone();
        let res = &payload["result"];
        let tool_nm = payload["tool"].as_str().unwrap_or("");

        if let Some(arm) = res["arm"]
            .as_str()
            .or_else(|| res["recommended_arm"].as_str())
            .filter(|a| *a == "left" || *a == "right")
        {
            self.last_active_arm = Some(arm.to_string());
        } else if res["left_claw"].is_number() && !res["right_claw"].is_number() {
            self.last_active_arm = Some("left".into());
        } else if res["right_claw"].is_number() && !res["left_claw"].is_number() {
            self.last_active_arm = Some("right".into());
        }

        if tool_nm == "x2_ik_locate_target" {
            audit.log(
                if res["ok"].as_bool() == Some(true) {
                    "INFO"
                } else {
                    "WARN"
                },
                "vision",
                "locate_probe",
                payload["task_id"].as_str(),
                format!(
                    "x2_ik_locate_target ok={} cam={} mode={}",
                    res["ok"].as_bool().unwrap_or(false),
                    res["camera"].as_str().unwrap_or("?"),
                    res["fusion_mode"]
                        .as_str()
                        .unwrap_or(res["error"].as_str().unwrap_or("?")),
                ),
                json!({
                    "ok": res["ok"],
                    "camera": res["camera"],
                    "point_base_m": res["point_base_m"],
                    "surface_point_base_m": res["surface_point_base_m"],
                    "depth_source": res["depth_source"],
                    "fusion_mode": res["fusion_mode"],
                }),
            );
            if res["ok"].as_bool() == Some(true) {
                if let Some(pt) = res["point_base_m"].as_array().filter(|a| a.len() == 3) {
                    let pt_arr = [
                        pt[0].as_f64().unwrap_or(0.0),
                        pt[1].as_f64().unwrap_or(0.0),
                        pt[2].as_f64().unwrap_or(0.0),
                    ];
                    let tgt = res["target"].as_str().unwrap_or("target");
                    let arm_rec = res["recommended_arm"].as_str().unwrap_or("?");
                    let dsrc = res["depth_source"].as_str().unwrap_or("tri_modal");
                    let cw = res["conflict_warning"].as_str().map(str::to_string);
                    let support_z_m = res["support_surface_z_m"]
                        .as_f64()
                        .or_else(|| res["object_3d_space"]["support_surface_z_m"].as_f64());
                    let vis_3d = res
                        .get("visible_3d_bounds_m")
                        .filter(|v| v.is_object())
                        .cloned()
                        .or_else(|| {
                            res["object_3d_space"]
                                .get("visible_3d_bounds_m")
                                .filter(|v| v.is_object())
                                .cloned()
                        });
                    let inf_3d = res
                        .get("inferred_3d_box_m")
                        .filter(|v| v.is_object())
                        .cloned()
                        .or_else(|| {
                            res["object_3d_space"]
                                .get("inferred_3d_box_m")
                                .filter(|v| v.is_object())
                                .cloned()
                        });
                    let gh_3d = res
                        .get("grasp_hints")
                        .filter(|v| v.is_object())
                        .cloned()
                        .or_else(|| {
                            res["object_3d_space"]
                                .get("grasp_hints")
                                .filter(|v| v.is_object())
                                .cloned()
                        });
                    let obj_extents = inf_3d
                        .as_ref()
                        .and_then(|b| b["extents_xyz"].as_array())
                        .filter(|a| a.len() == 3)
                        .map(|a| {
                            [
                                a[0].as_f64().unwrap_or(0.0),
                                a[1].as_f64().unwrap_or(0.0),
                                a[2].as_f64().unwrap_or(0.0),
                            ]
                        });
                    let z_band = gh_3d
                        .as_ref()
                        .and_then(|g| g["side_grasp_z_band_m"].as_array())
                        .filter(|a| a.len() == 2)
                        .map(|a| [a[0].as_f64().unwrap_or(0.0), a[1].as_f64().unwrap_or(0.0)]);
                    let summary = format!(
                        "target='{tgt}' center=[{:.3},{:.3},{:.3}] arm={arm_rec} src={dsrc}",
                        pt_arr[0], pt_arr[1], pt_arr[2]
                    );
                    let arm_opt = match arm_rec {
                        "left" | "right" => Some(arm_rec.to_string()),
                        _ => self.last_active_arm.clone(),
                    };
                    self.last_locate_anchor = Some(LocalizationAnchor {
                        target_base_m: pt_arr,
                        source: dsrc.to_string(),
                        arm: arm_opt.clone(),
                        summary,
                        conflict_warning: cw.clone(),
                        support_surface_z_m: support_z_m,
                        object_extents_m: obj_extents,
                        side_grasp_z_band_m: z_band,
                        visible_3d_bounds_m: vis_3d.clone(),
                        inferred_3d_box_m: inf_3d.clone(),
                        grasp_hints: gh_3d.clone(),
                    });
                    let _ = ui_tx.send(UiEvent {
                        event: "localization_anchor".into(),
                        ts_ms: now_unix_ms(),
                        data: json!({
                            "tool": "x2_ik_locate_target",
                            "target_base_m": pt_arr,
                            "support_surface_z_m": support_z_m,
                            "visible_3d_bounds_m": vis_3d,
                            "inferred_3d_box_m": inf_3d,
                            "grasp_hints": gh_3d,
                            "source": dsrc,
                            "arm": arm_opt,
                            "conflict_warning": cw,
                        }),
                    });
                }
            }
        } else if tool_nm == "x2_wrist_measure_gap" && res["ok"].as_bool() == Some(true) {
            if let Some(act_arm) = res["active_arm"]
                .as_str()
                .filter(|a| *a == "left" || *a == "right")
            {
                self.last_active_arm = Some(act_arm.to_string());
            }
            let wrist_cal = res["wrist_extrinsics_calibrated"]
                .as_bool()
                .unwrap_or(false);
            if let Some(pt) = res["target_base_m"].as_array().filter(|a| a.len() == 3) {
                let pt_arr = [
                    pt[0].as_f64().unwrap_or(0.0),
                    pt[1].as_f64().unwrap_or(0.0),
                    pt[2].as_f64().unwrap_or(0.0),
                ];
                if wrist_cal || self.last_locate_anchor.is_none() {
                    let prev = self.last_locate_anchor.as_ref();
                    self.last_locate_anchor = Some(LocalizationAnchor {
                        target_base_m: pt_arr,
                        source: format!(
                            "{}:{}",
                            res["mode"].as_str().unwrap_or("active_self"),
                            res["method"].as_str().unwrap_or("d405")
                        ),
                        arm: res["active_arm"]
                            .as_str()
                            .map(str::to_string)
                            .or_else(|| self.last_active_arm.clone()),
                        summary: format!(
                            "wrist target_base=[{:.3},{:.3},{:.3}]",
                            pt_arr[0], pt_arr[1], pt_arr[2]
                        ),
                        conflict_warning: res["conflict_warning"].as_str().map(str::to_string),
                        support_surface_z_m: prev.and_then(|p| p.support_surface_z_m),
                        object_extents_m: prev.and_then(|p| p.object_extents_m),
                        side_grasp_z_band_m: prev.and_then(|p| p.side_grasp_z_band_m),
                        visible_3d_bounds_m: prev.and_then(|p| p.visible_3d_bounds_m.clone()),
                        inferred_3d_box_m: prev.and_then(|p| p.inferred_3d_box_m.clone()),
                        grasp_hints: prev.and_then(|p| p.grasp_hints.clone()),
                    });
                }
            }
        } else if tool_nm == "x2_aim_observer_arm" && res["ok"].as_bool() == Some(true) {
            if let Some(obs_arm) = res["observer_arm"]
                .as_str()
                .filter(|a| *a == "left" || *a == "right")
            {
                self.active_observer_arm = Some(obs_arm.to_string());
                self.last_active_arm = Some(if obs_arm == "left" { "right" } else { "left" }.into());
            }
        } else if matches!(
            tool_nm,
            "x2_locomotion_move"
                | "x2_base_move_relative"
                | "x2_approach_target"
                | "x2_reset_neutral_stand"
                | "x2_upper_body_preset"
        ) && res["ok"].as_bool() == Some(true)
        {
            if matches!(
                tool_nm,
                "x2_locomotion_move" | "x2_base_move_relative" | "x2_approach_target"
            ) {
                self.last_locate_anchor = None;
            }
            self.active_observer_arm = None;
        }

        // Consecutive non-executed failure circuit breaker
        let st_str = payload["status"].as_str().unwrap_or("ok");
        let res_ok = res["ok"].as_bool();
        let tool_executed = res["executed"].as_bool() == Some(true)
            || res["execution"]["executed"].as_bool() == Some(true);
        if st_str == "error" || res_ok == Some(false) {
            if !tool_executed {
                if self.last_failed_tool.as_deref() == Some(tool_nm) {
                    self.consecutive_tool_fails += 1;
                } else {
                    self.last_failed_tool = Some(tool_nm.to_string());
                    self.consecutive_tool_fails = 1;
                }
                let max_fails = max_consecutive_fails.clamp(1, 50);
                let warn_threshold = (max_fails / 2).max(2);
                if self.consecutive_tool_fails >= warn_threshold {
                    let guard_msg = if self.consecutive_tool_fails >= max_fails {
                        format!(
                            "【熔断警告】工具 `{tool_nm}` 已连续失败 {}/{max_fails} 次，机械臂未产生有效动作！请立刻调用 finish_task(status='blocked') 如实汇报阻塞原因。",
                            self.consecutive_tool_fails
                        )
                    } else {
                        format!(
                            "【防死循环提醒】工具 `{tool_nm}` 已连续失败 {}/{max_fails} 次（arm_moved=false）。请更换策略或换手/移步，切勿原地重复相同参数。",
                            self.consecutive_tool_fails
                        )
                    };
                    if let Some(obj) = enriched.get_mut("result").and_then(Value::as_object_mut) {
                        obj.insert("_agent_loop_guard".into(), json!(guard_msg));
                    }
                }
            } else {
                self.last_failed_tool = None;
                self.consecutive_tool_fails = 0;
            }
        } else if Self::is_locomotion_tool(tool_nm) || Self::is_manipulation_tool(tool_nm) {
            self.last_failed_tool = None;
            self.consecutive_tool_fails = 0;
        }

        enriched
    }

    /// Execute fast in-process read-only tools (`list_skills`, `read_skill`, `memory_*`).
    /// Returns `Some((ok, result_for_model, result_for_ui))` if handled locally.
    pub async fn try_run_local_tool(
        name: &str,
        args: &Value,
        skills: &RwLock<SkillRegistry>,
        memory: &ContextMemoryStore,
    ) -> Option<(bool, Value, Value)> {
        if name == "list_skills" {
            let reg = skills.read().await;
            let v = reg.list_skills_json();
            return Some((true, v.clone(), v));
        }
        if name == "read_skill" {
            let req_path = args["path"].as_str().unwrap_or("");
            let read_res = {
                let reg = skills.read().await;
                reg.read_skill_json(req_path)
            };
            return match read_res {
                Ok(v) => {
                    let canon_path = v["path"].as_str().unwrap_or(req_path).to_string();
                    let content = v["content"].as_str().unwrap_or("");
                    let _ = memory.pin_loaded_skill(&canon_path, content).await;
                    Some((true, v.clone(), v))
                }
                Err(err) => {
                    let e = json!({ "ok": false, "error": err });
                    Some((false, e.clone(), e))
                }
            };
        }
        if name.starts_with("memory_") {
            let res = memory.dispatch_read_tool(name, args).await;
            return Some((true, res.clone(), res));
        }
        None
    }

    /// Build a compact (<80 tok) real-time telemetry JSON + recommended head camera (`front_center` | `rgbd_rgb`)
    /// for `video-agent-gateway` `tool.result.telemetry` and `FrameFeeder` auto-routing.
    pub async fn sample_compact_telemetry(
        &self,
        cc: &ControlCoreClient,
        memory: &ContextMemoryStore,
    ) -> (Value, String, [f32; 3]) {
        let tel = cc.get_telemetry().await.ok();
        let bev = cc.get_lidar_bev().await.ok();
        let odom = cc.get_leg_odom().await.ok();
        let slam = memory.slam_snapshot().await;

        let runtime_state = tel
            .as_ref()
            .and_then(|t| t["runtime"]["state"].as_str())
            .unwrap_or("unknown")
            .to_string();

        let mut joint_map: BTreeMap<String, f64> = BTreeMap::new();
        if let Some(arr) = tel.as_ref().and_then(|t| t["joints"].as_array()) {
            for j in arr {
                if let (Some(name), Some(fb)) = (j["name"].as_str(), j["feedback"].as_f64()) {
                    if fb.is_finite() {
                        joint_map.insert(name.to_string(), fb);
                    }
                }
            }
        }
        let left_claw = joint_map.get("left_claw_joint").copied();
        let right_claw = joint_map.get("right_claw_joint").copied();
        let left_tcp = compute_x2_tcp_base_m_with_offset(&joint_map, "left", -0.18);
        let right_tcp = compute_x2_tcp_base_m_with_offset(&joint_map, "right", -0.18);

        let pose_x = odom
            .as_ref()
            .and_then(|o| o["x"].as_f64().or_else(|| o["pose"]["x"].as_f64()))
            .or_else(|| slam["x"].as_f64())
            .unwrap_or(0.0) as f32;
        let pose_y = odom
            .as_ref()
            .and_then(|o| o["y"].as_f64().or_else(|| o["pose"]["y"].as_f64()))
            .or_else(|| slam["y"].as_f64())
            .unwrap_or(0.0) as f32;
        let pose_yaw_rad = odom
            .as_ref()
            .and_then(|o| o["yaw"].as_f64().or_else(|| o["pose"]["yaw"].as_f64()))
            .or_else(|| slam["yaw"].as_f64())
            .unwrap_or(0.0);
        let mut pose_yaw_deg = pose_yaw_rad.to_degrees() as f32;
        while pose_yaw_deg > 180.0 {
            pose_yaw_deg -= 360.0;
        }
        while pose_yaw_deg < -180.0 {
            pose_yaw_deg += 360.0;
        }

        let floor_front_m = bev.as_ref().and_then(|b| {
            let fl = &b["floor_nearest_m"];
            if fl["stale"].as_bool().unwrap_or(true) {
                None
            } else {
                fl["corridor_front"]
                    .as_f64()
                    .or_else(|| fl["front"].as_f64())
                    .filter(|v| v.is_finite())
            }
        });
        let lidar_front_m = bev
            .as_ref()
            .and_then(|b| b["nearest_m"]["front"].as_f64())
            .filter(|v| v.is_finite());

        let head_cam = if runtime_state == "upper_body_active"
            || self.last_active_arm.is_some()
            || floor_front_m.is_some_and(|d| d <= 0.55)
        {
            "rgbd_rgb".to_string()
        } else {
            "front_center".to_string()
        };

        let round3 = |p: [f64; 3]| -> [f64; 3] {
            [
                (p[0] * 1000.0).round() / 1000.0,
                (p[1] * 1000.0).round() / 1000.0,
                (p[2] * 1000.0).round() / 1000.0,
            ]
        };

        let mut compact = json!({
            "mode": runtime_state,
            "pose": [
                (pose_x as f64 * 1000.0).round() / 1000.0,
                (pose_y as f64 * 1000.0).round() / 1000.0,
                (pose_yaw_deg as f64 * 10.0).round() / 10.0
            ],
            "head_eye": head_cam,
            "claws": { "left": left_claw, "right": right_claw },
            "left_tcp": left_tcp.map(round3),
            "right_tcp": right_tcp.map(round3),
            "lidar_front_m": lidar_front_m.map(|v| (v * 100.0).round() / 100.0),
            "floor_corridor_m": floor_front_m.map(|v| (v * 100.0).round() / 100.0),
            "lidar_near_warn": lidar_front_m.is_some_and(|v| v < 0.50) && runtime_state != "upper_body_active",
        });

        if let Some(anc) = &self.last_locate_anchor {
            compact["locate_anchor"] = json!({
                "target_base_m": round3(anc.target_base_m),
                "arm": anc.arm,
                "support_surface_z_m": anc.support_surface_z_m,
                "side_grasp_z_band_m": anc.side_grasp_z_band_m,
            });
        }

        (compact, head_cam, [pose_x, pose_y, pose_yaw_deg])
    }
}
