//! Adaptive 1-3 Hz background video frame feeder for `video-agent-gateway`.
//!
//! Responsibilities:
//! - Streams T-mosaic 3-cam (`HEAD` + `L-WRIST` + `R-WRIST` in one frame) or optional `separate_3cam`
//!   at dynamic FPS driven by robot motion phase (`Idle` 1 Hz, `Locomotion` 2.5-3 Hz, `Manipulation` 1.5-2 Hz).
//! - Automatically backs off to 1.0 Hz when `epoch_frames_sent >= policy.epoch_backoff_frames`
//!   (leaving headroom before the 50-frame server Epoch watermark).
//! - Handles synchronous action-end tail frames (`flags = 0x03`) with a settle wait (`settle_delay_ms`)
//!   and freshness check (`age_ms < 150 ms`) strictly before `tool.result` is transmitted.
//! - Handles on-demand single-camera HD inspection frames (`x2_inspect_camera`, `flags = 0x03`).

use crate::config::DuplexStreamPolicy;
use crate::duplex::protocol::{
    pack_edvf, CAM_ID_HEAD_FRONT, CAM_ID_HEAD_RGBD, CAM_ID_INSPECT_HD, CAM_ID_T_MOSAIC_3CAM,
    CAM_ID_WRIST_LEFT, CAM_ID_WRIST_RIGHT, FLAG_ACTION_END_FRAME, FLAG_FORCE_KEYFRAME,
};
use crate::duplex::ws_client::DuplexWsSender;
use crate::executor::control_core_client::ControlCoreClient;
use crate::memory::store::ContextMemoryStore;
use crate::runtime::events::now_unix_ms;
use std::sync::{
    atomic::{AtomicU32, Ordering},
    Arc,
};
use std::time::Duration;
use tokio::sync::{mpsc, oneshot, watch};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotionPhase {
    Idle,
    LocomotionActive,
    ManipulationActive,
    Paused,
}

#[derive(Clone, Debug)]
pub struct FeederState {
    pub phase: MotionPhase,
    pub head_camera: String, // "front_center" | "rgbd_rgb"
    pub resolution_profile: String, // "cruise" | "default" | "roi_hd"
}

impl Default for FeederState {
    fn default() -> Self {
        Self {
            phase: MotionPhase::Idle,
            head_camera: "front_center".into(),
            resolution_profile: "default".into(),
        }
    }
}

pub enum FeederCommand {
    /// Wait `settle_delay_ms`, capture a crisp post-action frame, push with `flags=0x03` via high-priority WS channel.
    SendActionEnd {
        head_camera: String,
        resolution_profile: String,
        reply: oneshot::Sender<Result<u32, String>>,
    },
    /// Push a single uncropped HD camera frame (`x2_inspect_camera`) with `flags=0x03`.
    SendSingleInspect {
        camera: String,
        resolution_profile: String,
        grid: bool,
        reply: oneshot::Sender<Result<serde_json::Value, String>>,
    },
    ResetEpochCounter,
}

pub struct FrameFeederHandle {
    pub state_tx: watch::Sender<FeederState>,
    pub cmd_tx: mpsc::Sender<FeederCommand>,
    pub epoch_frames_sent: Arc<AtomicU32>,
    pub effective_fps_x10: Arc<AtomicU32>,
    task: tokio::task::JoinHandle<()>,
}

impl FrameFeederHandle {
    pub fn set_state(&self, st: FeederState) {
        let _ = self.state_tx.send(st);
    }

    pub fn epoch_frames(&self) -> u32 {
        self.epoch_frames_sent.load(Ordering::Relaxed)
    }

    pub fn current_fps(&self) -> f32 {
        self.effective_fps_x10.load(Ordering::Relaxed) as f32 / 10.0
    }

    pub fn reset_epoch_frames(&self) {
        self.epoch_frames_sent.store(0, Ordering::Relaxed);
        let _ = self.cmd_tx.try_send(FeederCommand::ResetEpochCounter);
    }

    pub async fn send_action_end_frame(
        &self,
        head_camera: String,
        resolution_profile: String,
    ) -> Result<u32, String> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(FeederCommand::SendActionEnd {
                head_camera,
                resolution_profile,
                reply: tx,
            })
            .await
            .map_err(|_| "frame_feeder_stopped".to_string())?;
        tokio::time::timeout(Duration::from_secs(4), rx)
            .await
            .map_err(|_| "action_end_frame_timeout".to_string())?
            .map_err(|_| "action_end_frame_cancelled".to_string())?
    }

    pub async fn send_inspect_camera_frame(
        &self,
        camera: String,
        resolution_profile: String,
        grid: bool,
    ) -> Result<serde_json::Value, String> {
        let (tx, rx) = oneshot::channel();
        self.cmd_tx
            .send(FeederCommand::SendSingleInspect {
                camera,
                resolution_profile,
                grid,
                reply: tx,
            })
            .await
            .map_err(|_| "frame_feeder_stopped".to_string())?;
        tokio::time::timeout(Duration::from_secs(4), rx)
            .await
            .map_err(|_| "inspect_frame_timeout".to_string())?
            .map_err(|_| "inspect_frame_cancelled".to_string())?
    }
}

impl Drop for FrameFeederHandle {
    fn drop(&mut self) {
        self.task.abort();
    }
}

fn profile_str_to_code(profile: &str) -> u8 {
    match profile.trim() {
        "cruise" => 0,
        "roi_hd" => 2,
        _ => 1,
    }
}

fn camera_to_cam_id(cam: &str) -> u16 {
    match cam {
        "front_center" => CAM_ID_HEAD_FRONT,
        "rgbd_rgb" => CAM_ID_HEAD_RGBD,
        "wrist_left_rgb" => CAM_ID_WRIST_LEFT,
        "wrist_right_rgb" => CAM_ID_WRIST_RIGHT,
        _ => CAM_ID_INSPECT_HD,
    }
}

async fn sample_pose_xyz_deg(cc: &ControlCoreClient, memory: &ContextMemoryStore) -> [f32; 3] {
    let odom = cc.get_leg_odom().await.ok();
    let slam = memory.slam_snapshot().await;
    let x = odom
        .as_ref()
        .and_then(|o| o["x"].as_f64().or_else(|| o["pose"]["x"].as_f64()))
        .or_else(|| slam["x"].as_f64())
        .unwrap_or(0.0) as f32;
    let y = odom
        .as_ref()
        .and_then(|o| o["y"].as_f64().or_else(|| o["pose"]["y"].as_f64()))
        .or_else(|| slam["y"].as_f64())
        .unwrap_or(0.0) as f32;
    let yaw_rad = odom
        .as_ref()
        .and_then(|o| o["yaw"].as_f64().or_else(|| o["pose"]["yaw"].as_f64()))
        .or_else(|| slam["yaw"].as_f64())
        .unwrap_or(0.0);
    let mut yaw_deg = yaw_rad.to_degrees() as f32;
    while yaw_deg > 180.0 {
        yaw_deg -= 360.0;
    }
    while yaw_deg < -180.0 {
        yaw_deg += 360.0;
    }
    [x, y, yaw_deg]
}

async fn push_layout_frames(
    cc: &ControlCoreClient,
    memory: &ContextMemoryStore,
    ws: &DuplexWsSender,
    policy: &DuplexStreamPolicy,
    head_camera: &str,
    profile_str: &str,
    flags: u32,
    high_priority: bool,
) -> Result<u32, String> {
    let pose = sample_pose_xyz_deg(cc, memory).await;
    let ts_ms = now_unix_ms();
    let pcode = profile_str_to_code(profile_str);

    if policy.frame_layout == "separate_3cam" {
        let cams = [head_camera, "wrist_left_rgb", "wrist_right_rgb"];
        let mut pushed = 0u32;
        for (idx, cam) in cams.iter().enumerate() {
            let Ok(frame) = cc
                .get_duplex_frame_jpeg(profile_str, "single", cam, false, 80)
                .await
            else {
                continue;
            };
            // Only put FLAG_ACTION_END_FRAME on the last frame of the 3-frame burst so microbatch flushes once.
            let f_flags = if (flags & FLAG_ACTION_END_FRAME) != 0 && idx + 1 < cams.len() {
                flags & !FLAG_ACTION_END_FRAME
            } else {
                flags
            };
            let pkt = pack_edvf(
                pcode,
                camera_to_cam_id(cam),
                ts_ms,
                pose[0],
                pose[1],
                pose[2],
                f_flags,
                &frame.jpeg,
            );
            if high_priority {
                ws.send_binary_priority(pkt)?;
                pushed += 1;
            } else if ws.try_send_video_frame(pkt) {
                pushed += 1;
            }
        }
        if pushed == 0 {
            return Err("no_separate_3cam_frames_available".into());
        }
        return Ok(pushed);
    }

    // Default: asymmetric T-mosaic 3-cam single frame (108/192/300 tok, 100% dedup compatible)
    let mut frame = cc
        .get_duplex_frame_jpeg(profile_str, "t_mosaic_3cam", head_camera, false, 80)
        .await?;
    // For action-end decision frames, retry once if media pipeline returned a slightly stale frame (>150ms)
    if (flags & FLAG_ACTION_END_FRAME) != 0 && frame.age_ms > 150 {
        tokio::time::sleep(Duration::from_millis(60)).await;
        if let Ok(fresher) = cc
            .get_duplex_frame_jpeg(profile_str, "t_mosaic_3cam", head_camera, false, 80)
            .await
        {
            frame = fresher;
        }
    }
    let pkt = pack_edvf(
        pcode,
        CAM_ID_T_MOSAIC_3CAM,
        ts_ms,
        pose[0],
        pose[1],
        pose[2],
        flags,
        &frame.jpeg,
    );
    if high_priority {
        ws.send_binary_priority(pkt)?;
        Ok(1)
    } else if ws.try_send_video_frame(pkt) {
        Ok(1)
    } else {
        Ok(0)
    }
}

pub fn spawn_frame_feeder(
    cc: Arc<ControlCoreClient>,
    memory: Arc<ContextMemoryStore>,
    ws: DuplexWsSender,
    policy: DuplexStreamPolicy,
    initial_state: FeederState,
) -> FrameFeederHandle {
    let policy = policy.normalize();
    let (state_tx, mut state_rx) = watch::channel(initial_state);
    let (cmd_tx, mut cmd_rx) = mpsc::channel::<FeederCommand>(16);
    let epoch_frames_sent = Arc::new(AtomicU32::new(0));
    let effective_fps_x10 = Arc::new(AtomicU32::new((policy.idle_fps * 10.0).round() as u32));

    let frames_counter = epoch_frames_sent.clone();
    let fps_gauge = effective_fps_x10.clone();

    let task = tokio::spawn(async move {
        loop {
            let st = state_rx.borrow().clone();
            let base_fps = match st.phase {
                MotionPhase::Paused => 0.0,
                MotionPhase::Idle => policy.idle_fps,
                MotionPhase::LocomotionActive => policy.locomotion_fps,
                MotionPhase::ManipulationActive => policy.manipulation_fps,
            };
            // Epoch watermark adaptive backoff: once >= epoch_backoff_frames (default 32/50),
            // clamp background streaming rate to 1.0 Hz to reserve remaining frames for action-end keyframes.
            let eff_fps = if base_fps <= 0.0 {
                0.0
            } else if frames_counter.load(Ordering::Relaxed) >= policy.epoch_backoff_frames {
                base_fps.min(1.0)
            } else {
                base_fps
            };
            fps_gauge.store((eff_fps * 10.0).round() as u32, Ordering::Relaxed);

            let sleep_fut = async {
                if eff_fps <= 0.0 {
                    std::future::pending::<()>().await;
                } else {
                    let ms = (1000.0 / eff_fps).round().clamp(200.0, 2000.0) as u64;
                    tokio::time::sleep(Duration::from_millis(ms)).await;
                }
            };

            tokio::select! {
                biased;
                cmd = cmd_rx.recv() => {
                    let Some(cmd) = cmd else { break };
                    match cmd {
                        FeederCommand::ResetEpochCounter => {
                            frames_counter.store(0, Ordering::Relaxed);
                        }
                        FeederCommand::SendActionEnd { head_camera, resolution_profile, reply } => {
                            if policy.settle_delay_ms > 0 {
                                tokio::time::sleep(Duration::from_millis(policy.settle_delay_ms)).await;
                            }
                            let res = push_layout_frames(
                                &cc,
                                &memory,
                                &ws,
                                &policy,
                                &head_camera,
                                &resolution_profile,
                                FLAG_FORCE_KEYFRAME | FLAG_ACTION_END_FRAME,
                                true,
                            ).await;
                            if let Ok(n) = res {
                                frames_counter.fetch_add(n, Ordering::Relaxed);
                            }
                            let _ = reply.send(res);
                        }
                        FeederCommand::SendSingleInspect { camera, resolution_profile, grid, reply } => {
                            let pose = sample_pose_xyz_deg(&cc, &memory).await;
                            let ts_ms = now_unix_ms();
                            let pcode = profile_str_to_code(&resolution_profile);
                            let res = match cc
                                .get_duplex_frame_jpeg(&resolution_profile, "single", &camera, grid, 82)
                                .await
                            {
                                Ok(frame) => {
                                    let pkt = pack_edvf(
                                        pcode,
                                        camera_to_cam_id(&camera),
                                        ts_ms,
                                        pose[0],
                                        pose[1],
                                        pose[2],
                                        FLAG_FORCE_KEYFRAME | FLAG_ACTION_END_FRAME,
                                        &frame.jpeg,
                                    );
                                    match ws.send_binary_priority(pkt) {
                                        Ok(()) => {
                                            frames_counter.fetch_add(1, Ordering::Relaxed);
                                            Ok(serde_json::json!({
                                                "ok": true,
                                                "camera": camera,
                                                "profile": resolution_profile,
                                                "width": frame.width,
                                                "height": frame.height,
                                                "age_ms": frame.age_ms,
                                                "coord_grid": grid,
                                                "note": "已推送单路高清全幅画面至双工会话，可直接读取 0..1000 像素坐标进行精准定位。"
                                            }))
                                        }
                                        Err(e) => Err(e),
                                    }
                                }
                                Err(e) => Err(e),
                            };
                            let _ = reply.send(res);
                        }
                    }
                }
                changed = state_rx.changed() => {
                    if changed.is_err() {
                        break;
                    }
                }
                _ = sleep_fut => {
                    if let Ok(n) = push_layout_frames(
                        &cc,
                        &memory,
                        &ws,
                        &policy,
                        &st.head_camera,
                        &st.resolution_profile,
                        0,
                        false,
                    ).await {
                        if n > 0 {
                            frames_counter.fetch_add(n, Ordering::Relaxed);
                        }
                    }
                }
            }
        }
    });

    FrameFeederHandle {
        state_tx,
        cmd_tx,
        epoch_frames_sent,
        effective_fps_x10,
        task,
    }
}
