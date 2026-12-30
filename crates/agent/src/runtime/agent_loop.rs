use crate::audit::recorder::AuditRecorder;
use crate::config::{AgentConfig, AgentInteractionMode, ModelProfile, ThinkingLevel};
use crate::duplex::session_runner::DuplexSessionRunner;
use crate::executor::action_executor::ActionExecutor;
use crate::memory::extractor::AsyncMemoryExtractor;
use crate::memory::store::ContextMemoryStore;
use crate::runtime::events::{now_unix_ms, Priority, TurnRuntimeStatus, UiEvent};
use crate::runtime::llm_flash::{FlashLlmClient, StepOptions};
use crate::runtime::queues::DualQueueBus;
use crate::skills::registry::SkillRegistry;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;
use tokio::sync::{broadcast, RwLock};

#[derive(Clone, Debug)]
struct LocalizationAnchor {
    target_base_m: [f64; 3],
    source: String,
    arm: Option<String>,
    summary: String,
    conflict_warning: Option<String>,
    support_surface_z_m: Option<f64>,
    object_extents_m: Option<[f64; 3]>,
    side_grasp_z_band_m: Option<[f64; 2]>,
    visible_3d_bounds_m: Option<Value>,
    inferred_3d_box_m: Option<Value>,
    grasp_hints: Option<Value>,
}

pub struct AgentLoop {
    pub bus: Arc<DualQueueBus>,
    pub memory: Arc<ContextMemoryStore>,
    pub extractor: Arc<AsyncMemoryExtractor>,
    pub skills: Arc<RwLock<SkillRegistry>>,
    pub executor: Arc<ActionExecutor>,
    pub llm: Arc<FlashLlmClient>,
    pub config: Arc<RwLock<AgentConfig>>,
    pub audit: Arc<AuditRecorder>,
    pub turn_status: Arc<RwLock<TurnRuntimeStatus>>,
    pub ui_tx: broadcast::Sender<UiEvent>,
    pub duplex: Option<Arc<DuplexSessionRunner>>,
}

async fn wait_epoch_advanced(rx: &mut tokio::sync::watch::Receiver<u64>, active_epoch: u64) {
    loop {
        if *rx.borrow() != active_epoch {
            return;
        }
        if rx.changed().await.is_err() {
            std::future::pending::<()>().await;
        }
    }
}

impl AgentLoop {
    fn emit(&self, event: &str, data: serde_json::Value) {
        let _ = self.ui_tx.send(UiEvent {
            event: event.to_string(),
            ts_ms: now_unix_ms(),
            data,
        });
    }

    async fn set_turn_status(&self, st: TurnRuntimeStatus) {
        let val = serde_json::to_value(&st).unwrap_or_else(|_| json!({}));
        *self.turn_status.write().await = st;
        self.emit("turn_status", val);
    }

    pub async fn run_forever(&self) {
        let mut steps_in_turn: usize = 0;
        let mut turn_active: bool = false;
        let mut active_epoch: u64 = self.bus.current_epoch();
        let mut epoch_rx = self.bus.subscribe_epoch();
        let mut pending_tool_calls: usize = 0;
        let mut turn_started_ms: Option<u64> = None;
        let mut turn_model_id: Option<String> = None;
        let mut turn_thinking: Option<ThinkingLevel> = None;
        let mut turn_dry_run: Option<bool> = None;
        let mut last_user_text: String = String::new();
        let mut last_active_arm: Option<String> = None;
        let mut active_observer_arm: Option<String> = None;
        let mut last_locate_anchor: Option<LocalizationAnchor> = None;
        let mut last_failed_tool: Option<String> = None;
        let mut consecutive_tool_fails: u32 = 0;

        loop {
            let msg = self.bus.pop_message().await;

            match msg.kind.as_str() {
                "task_start" | "user_msg" => {
                    if msg.epoch != self.bus.current_epoch() {
                        continue;
                    }
                    // Route dispatch: Video-Duplex mode vs Classic HTTP mode (single consumer of DualQueueBus)
                    let req_model_id = msg.payload["model_id"].as_str().map(str::to_string);
                    let cfg_now = self.config.read().await.clone();
                    let explicit_profile = req_model_id
                        .as_deref()
                        .and_then(|id| cfg_now.models.iter().find(|m| m.id == id).cloned());
                    let want_duplex = explicit_profile
                        .as_ref()
                        .map(|p| p.provider.is_duplex())
                        .unwrap_or(cfg_now.interaction_mode == AgentInteractionMode::VideoDuplex);

                    if want_duplex {
                        let duplex_profile = explicit_profile
                            .filter(|p| p.provider.is_duplex())
                            .or_else(|| cfg_now.resolve_duplex_model(req_model_id.as_deref()));
                        match (duplex_profile, &self.duplex) {
                            (Some(dprof), Some(runner)) => {
                                runner.run_session(msg, dprof).await;
                                let _ = self.bus.dispatch_next_task_if_any().await;
                                continue;
                            }
                            (None, _) => {
                                let err = "no_duplex_model_configured: 当前处于实时双工模式，请先在「Agent 配置」页面添加至少一个 4×4090 双工模型（video_duplex）";
                                self.emit("agent_error", json!({ "route": "video_duplex", "error": err }));
                                self.set_turn_status(TurnRuntimeStatus {
                                    phase: "error".into(),
                                    route: Some("video_duplex".into()),
                                    step: 0,
                                    max_steps: cfg_now.max_steps_per_turn.clamp(1, 500),
                                    task_id: None,
                                    model_id: None,
                                    current_tool: None,
                                    started_ms: None,
                                    updated_ms: now_unix_ms(),
                                    duration_ms: None,
                                    reason: Some("no_duplex_model_configured".into()),
                                    summary: Some(err.into()),
                                })
                                .await;
                                continue;
                            }
                            (_, None) => {
                                let err = "duplex_runner_uninitialized";
                                self.emit("agent_error", json!({ "route": "video_duplex", "error": err }));
                                continue;
                            }
                        }
                    }

                    active_epoch = msg.epoch;
                    turn_active = true;
                    pending_tool_calls = 0;
                    steps_in_turn = 0;
                    last_locate_anchor = None;
                    last_failed_tool = None;
                    consecutive_tool_fails = 0;
                    turn_started_ms = Some(now_unix_ms());
                    if msg.kind == "task_start" {
                        turn_model_id = req_model_id;
                        turn_thinking = msg.payload["thinking_level"]
                            .as_str()
                            .and_then(ThinkingLevel::from_str_opt);
                        turn_dry_run = msg.payload["dry_run"].as_bool();
                        last_user_text = msg.payload["goal"].as_str().unwrap_or("").to_string();
                        self.memory.start_task(msg.payload.clone()).await;
                        self.emit("task_started", msg.payload.clone());
                    } else {
                        if let Some(mid) = req_model_id {
                            turn_model_id = Some(mid);
                        }
                        if let Some(th) = msg.payload["thinking_level"]
                            .as_str()
                            .and_then(ThinkingLevel::from_str_opt)
                        {
                            turn_thinking = Some(th);
                        }
                        if let Some(dr) = msg.payload["dry_run"].as_bool() {
                            turn_dry_run = Some(dr);
                        }
                        last_user_text = msg.payload["text"].as_str().unwrap_or("").to_string();
                    }
                }
                "interrupt" => {
                    let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                    let max_steps = self.config.read().await.max_steps_per_turn.clamp(1, 500);
                    let reason = msg.payload["reason"]
                        .as_str()
                        .unwrap_or("interrupt")
                        .to_string();
                    active_epoch = self.bus.current_epoch();
                    turn_active = false;
                    pending_tool_calls = 0;
                    steps_in_turn = 0;
                    last_locate_anchor = None;
                    last_failed_tool = None;
                    consecutive_tool_fails = 0;
                    turn_started_ms = None;
                    last_active_arm = None;
                    active_observer_arm = None;
                    self.memory.record_interrupt(msg.payload.clone()).await;
                    self.set_turn_status(TurnRuntimeStatus {
                        route: Some("classic".into()),
                        phase: "interrupted".into(),
                        step: 0,
                        max_steps,
                        task_id: None,
                        model_id: turn_model_id.clone(),
                        current_tool: None,
                        started_ms: None,
                        updated_ms: now_unix_ms(),
                        duration_ms: dur,
                        reason: Some(reason.clone()),
                        summary: Some(format!("已中断: {reason}")),
                    })
                    .await;
                    self.emit(
                        "agent_reply",
                        json!({
                            "kind": "interrupted",
                            "text": "",
                            "reason": reason,
                            "action_only": true,
                        }),
                    );
                    continue;
                }
                "action_result" => {
                    // Hard gate: drop any stale or post-stop action_result so AgentLoop NEVER restarts after stop
                    if !turn_active || msg.epoch != active_epoch || msg.epoch != self.bus.current_epoch() {
                        continue;
                    }
                    let res = &msg.payload["result"];
                    if let Some(arm) = res["arm"]
                        .as_str()
                        .or_else(|| res["recommended_arm"].as_str())
                        .filter(|a| *a == "left" || *a == "right")
                    {
                        last_active_arm = Some(arm.to_string());
                    } else if res["left_claw"].is_number() && !res["right_claw"].is_number() {
                        last_active_arm = Some("left".into());
                    } else if res["right_claw"].is_number() && !res["left_claw"].is_number() {
                        last_active_arm = Some("right".into());
                    }
                    let mut enriched_payload = msg.payload.clone();
                    let tool_nm = msg.payload["tool"].as_str().unwrap_or("");
                    if tool_nm == "x2_ik_locate_target" {
                        // Record compact cross-sensor diagnostic probe summary into agent-audit.jsonl on every call
                        self.audit.log(
                            if res["ok"].as_bool() == Some(true) {
                                "INFO"
                            } else {
                                "WARN"
                            },
                            "vision",
                            "locate_probe",
                            msg.payload["task_id"].as_str(),
                            format!(
                                "x2_ik_locate_target ok={} cam={} mode={} t_stereo={:?} t_lidar={:?} t_rgbd={:?} diff_mm={}",
                                res["ok"].as_bool().unwrap_or(false),
                                res["camera"].as_str().unwrap_or("?"),
                                res["fusion_mode"].as_str().unwrap_or(res["error"].as_str().unwrap_or("?")),
                                res["t_stereo_m"].as_f64().or_else(|| res["candidate_t_stereo_m"].as_f64()),
                                res["t_lidar_m"].as_f64().or_else(|| res["candidate_t_lidar_m"].as_f64()),
                                res["t_rgbd_m"].as_f64().or_else(|| res["candidate_t_rgbd_m"].as_f64()),
                                res["pairwise_diffs_mm"],
                            ),
                            json!({
                                "ok": res["ok"],
                                "camera": res["camera"],
                                "point_base_m": res["point_base_m"],
                                "surface_point_base_m": res["surface_point_base_m"],
                                "depth_source": res["depth_source"],
                                "fusion_mode": res["fusion_mode"],
                                "virtual_pitch_deg": res["virtual_pitch_deg"],
                                "virtual_fx_px": res["virtual_fx_px"],
                                "stereo_photo_consistency": res["stereo_photo_consistency"],
                                "stereo_dv_local_subpx": res["stereo_dv_local_subpx"],
                                "stereo_lr_age_diff_ms": res["stereo_lr_age_diff_ms"],
                                "t_stereo_m": res["t_stereo_m"],
                                "t_lidar_m": res["t_lidar_m"],
                                "t_rgbd_m": res["t_rgbd_m"],
                                "t_plane_m": res["t_plane_m"],
                                "pairwise_diffs_mm": res["pairwise_diffs_mm"],
                                "ray_to_lidar_delta_xyz_mm": res["ray_to_lidar_delta_xyz_mm"],
                                "waist_q_rad": res["waist_q_rad"],
                                "calibration_active": res["calibration_active"],
                                "probe_log_file": res["probe_log_file"],
                            }),
                        );
                    }
                    if tool_nm == "x2_ik_locate_target" && res["ok"].as_bool() == Some(true) {
                        if let Some(pt) = res["point_base_m"].as_array().filter(|a| a.len() == 3) {
                            let pt_arr = [
                                pt[0].as_f64().unwrap_or(0.0),
                                pt[1].as_f64().unwrap_or(0.0),
                                pt[2].as_f64().unwrap_or(0.0),
                            ];
                            let tgt = res["target"].as_str().unwrap_or("target");
                            let arm_rec = res["recommended_arm"].as_str().unwrap_or("?");
                            let dsrc = res["depth_source"].as_str().unwrap_or("tri_modal");
                            let reach = res["reachable"].as_bool().unwrap_or(false);
                            let cw = res["conflict_warning"].as_str().map(str::to_string);
                            let surf_str = res["surface_point_base_m"]
                                .as_array()
                                .filter(|a| a.len() == 3)
                                .map(|s| {
                                    format!(
                                        " surface=[{:.3},{:.3},{:.3}]",
                                        s[0].as_f64().unwrap_or(0.0),
                                        s[1].as_f64().unwrap_or(0.0),
                                        s[2].as_f64().unwrap_or(0.0)
                                    )
                                })
                                .unwrap_or_default();
                            let size_str = res["apparent_size_m"]
                                .as_array()
                                .filter(|a| a.len() == 2)
                                .map(|sz| {
                                    format!(
                                        " 表观尺寸≈{:.1}x{:.1}cm",
                                        sz[0].as_f64().unwrap_or(0.0) * 100.0,
                                        sz[1].as_f64().unwrap_or(0.0) * 100.0
                                    )
                                })
                                .unwrap_or_default();
                            let support_z_m = res["support_surface_z_m"].as_f64().or_else(|| {
                                res["object_3d_space"]["support_surface_z_m"].as_f64()
                            });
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
                                .map(|a| {
                                    [
                                        a[0].as_f64().unwrap_or(0.0),
                                        a[1].as_f64().unwrap_or(0.0),
                                    ]
                                });
                            let space_3d_str = if let Some(ib) = inf_3d.as_ref() {
                                let sup_part = support_z_m
                                    .map(|z| format!("支撑面z={z:.3}m "))
                                    .unwrap_or_default();
                                let vis_part = vis_3d
                                    .as_ref()
                                    .and_then(|vb| {
                                        let vx = vb["x"].as_array()?;
                                        let vy = vb["y"].as_array()?;
                                        let vz = vb["z"].as_array()?;
                                        if vx.len() == 2 && vy.len() == 2 && vz.len() == 2 {
                                            Some(format!(
                                                "实测点云X=[{:.3}..{:.3}] Y=[{:.3}..{:.3}] Z=[{:.3}..{:.3}] ",
                                                vx[0].as_f64().unwrap_or(0.0),
                                                vx[1].as_f64().unwrap_or(0.0),
                                                vy[0].as_f64().unwrap_or(0.0),
                                                vy[1].as_f64().unwrap_or(0.0),
                                                vz[0].as_f64().unwrap_or(0.0),
                                                vz[1].as_f64().unwrap_or(0.0),
                                            ))
                                        } else {
                                            None
                                        }
                                    })
                                    .unwrap_or_default();
                                let ext_part = obj_extents
                                    .map(|e| {
                                        format!(
                                            "推断3D框={:.1}×{:.1}×{:.1}cm{} ",
                                            e[0] * 100.0,
                                            e[1] * 100.0,
                                            e[2] * 100.0,
                                            if ib["back_face_inferred"].as_bool() == Some(true) {
                                                "(背面对称推断)"
                                            } else {
                                                "(顶面实测)"
                                            }
                                        )
                                    })
                                    .unwrap_or_default();
                                let zb_part = z_band
                                    .map(|zb| format!("推荐侧抓Z带=[{:.3}..{:.3}]m ", zb[0], zb[1]))
                                    .unwrap_or_default();
                                let fit_part = gh_3d
                                    .as_ref()
                                    .map(|g| {
                                        let w_ok = g["width_fits_gripper_10cm"].as_bool().unwrap_or(true);
                                        let td = g["top_down_recommended"].as_bool().unwrap_or(false);
                                        format!(
                                            "10cm张口适配={}{}",
                                            w_ok,
                                            if td { " [极矮扁平物建议慎侧抓]" } else { "" }
                                        )
                                    })
                                    .unwrap_or_default();
                                format!(" | 3D空间: {sup_part}{vis_part}{ext_part}{zb_part}{fit_part}")
                            } else {
                                String::new()
                            };
                            let mut ov_parts = Vec::new();
                            if let Some(ov) = res["overlays"].as_object() {
                                for cam_k in ["rgbd_rgb", "front_center", "stereo_left", "stereo_right"] {
                                    if let Some(np) = ov
                                        .get(cam_k)
                                        .and_then(|v| v["norm1000_point"].as_array())
                                        .filter(|a| a.len() == 2)
                                    {
                                        ov_parts.push(format!(
                                            "{cam_k}=[{:.0},{:.0}]",
                                            np[0].as_f64().unwrap_or(0.0),
                                            np[1].as_f64().unwrap_or(0.0)
                                        ));
                                    }
                                }
                            }
                            let summary = format!(
                                "target='{tgt}'{surf_str} center=[{:.3},{:.3},{:.3}]{size_str}{space_3d_str} arm={arm_rec} reachable={reach} src={dsrc}{}{}",
                                pt_arr[0],
                                pt_arr[1],
                                pt_arr[2],
                                if ov_parts.is_empty() {
                                    String::new()
                                } else {
                                    format!(" 投影(0..1000): {}", ov_parts.join(" "))
                                },
                                cw.as_deref()
                                    .map(|w| format!(" [冲突告警: {w}]"))
                                    .unwrap_or_default()
                            );
                            let arm_opt = match arm_rec {
                                "left" | "right" => Some(arm_rec.to_string()),
                                _ => last_active_arm.clone(),
                            };
                            last_locate_anchor = Some(LocalizationAnchor {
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
                            self.emit(
                                "localization_anchor",
                                json!({
                                    "tool": "x2_ik_locate_target",
                                    "target_base_m": pt_arr,
                                    "surface_point_base_m": res["surface_point_base_m"],
                                    "center_source": res["center_source"],
                                    "support_surface_z_m": support_z_m,
                                    "visible_3d_bounds_m": vis_3d,
                                    "inferred_3d_box_m": inf_3d,
                                    "grasp_hints": gh_3d,
                                    "source": dsrc,
                                    "arm": arm_opt,
                                    "stereo_ready": res["stereo_ready"],
                                    "degraded_modalities": res["degraded_modalities"],
                                    "conflict_warning": cw,
                                }),
                            );
                        }
                    } else if tool_nm == "x2_wrist_measure_gap" && res["ok"].as_bool() == Some(true) {
                        if let Some(act_arm) = res["active_arm"]
                            .as_str()
                            .filter(|a| *a == "left" || *a == "right")
                        {
                            last_active_arm = Some(act_arm.to_string());
                        }
                        let wrist_cal = res["wrist_extrinsics_calibrated"].as_bool().unwrap_or(false);
                        if let Some(pt) = res["target_base_m"].as_array().filter(|a| a.len() == 3) {
                            let pt_arr = [
                                pt[0].as_f64().unwrap_or(0.0),
                                pt[1].as_f64().unwrap_or(0.0),
                                pt[2].as_f64().unwrap_or(0.0),
                            ];
                            let method = res["method"].as_str().unwrap_or("d405_wrist");
                            let wmode = res["mode"].as_str().unwrap_or("active_self");
                            let act_arm = res["active_arm"].as_str().map(str::to_string);
                            let cw = res["conflict_warning"].as_str().map(str::to_string);
                            let raw_mm = res["raw_delta_norm_mm"].as_f64();
                            // Only overwrite the authoritative 3D anchor when wrist extrinsics are calibrated
                            // (or if no head anchor exists yet), so uncalibrated wrist mount tilt never corrupts
                            // a calibrated/fused head anchor!
                            if wrist_cal || last_locate_anchor.is_none() {
                                let prev = last_locate_anchor.as_ref();
                                let summary = format!(
                                    "wrist({wmode}/{method}) target_base=[{:.3},{:.3},{:.3}] arm={} |Δ|={}mm{}",
                                    pt_arr[0],
                                    pt_arr[1],
                                    pt_arr[2],
                                    act_arm.as_deref().unwrap_or("?"),
                                    raw_mm.map(|v| format!("{v:.1}")).unwrap_or_else(|| "?".into()),
                                    cw.as_deref()
                                        .map(|w| format!(" [告警: {w}]"))
                                        .unwrap_or_default()
                                );
                                last_locate_anchor = Some(LocalizationAnchor {
                                    target_base_m: pt_arr,
                                    source: format!("{wmode}:{method}"),
                                    arm: act_arm.clone().or_else(|| last_active_arm.clone()),
                                    summary,
                                    conflict_warning: cw.clone(),
                                    support_surface_z_m: prev.and_then(|p| p.support_surface_z_m),
                                    object_extents_m: prev.and_then(|p| p.object_extents_m),
                                    side_grasp_z_band_m: prev.and_then(|p| p.side_grasp_z_band_m),
                                    visible_3d_bounds_m: prev.and_then(|p| p.visible_3d_bounds_m.clone()),
                                    inferred_3d_box_m: prev.and_then(|p| p.inferred_3d_box_m.clone()),
                                    grasp_hints: prev.and_then(|p| p.grasp_hints.clone()),
                                });
                            }
                            self.emit(
                                "localization_anchor",
                                json!({
                                    "tool": "x2_wrist_measure_gap",
                                    "mode": wmode,
                                    "method": method,
                                    "target_base_m": pt_arr,
                                    "active_tcp_base_m": res["active_tcp_base_m"],
                                    "recommended_delta_base_m": res["recommended_delta_base_m"],
                                    "forward_gap_mm": res["forward_gap_mm"],
                                    "lateral_offset_mm": res["lateral_offset_mm"],
                                    "vertical_offset_mm": res["vertical_offset_mm"],
                                    "d405_surface_z_m": res["d405_surface_z_m"],
                                    "d405_tip_vs_fk_residual_mm": res["d405_tip_vs_fk_residual_mm"],
                                    "rejected_candidates": res["rejected_candidates"],
                                    "source": format!("{wmode}:{method}"),
                                    "arm": act_arm,
                                    "observer_arm": res["observer_arm"],
                                    "conflict_warning": cw,
                                }),
                            );
                        }
                    } else if tool_nm == "x2_aim_observer_arm" && res["ok"].as_bool() == Some(true) {
                        if let Some(obs_arm) = res["observer_arm"]
                            .as_str()
                            .filter(|a| *a == "left" || *a == "right")
                        {
                            active_observer_arm = Some(obs_arm.to_string());
                            let grasping_arm = if obs_arm == "left" { "right" } else { "left" };
                            last_active_arm = Some(grasping_arm.to_string());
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
                            // Base moved: invalidate pre-move 3D localization anchor
                            last_locate_anchor = None;
                        }
                        active_observer_arm = None;
                    }
                    let st_str = msg.payload["status"].as_str().unwrap_or("ok");
                    let res_ok = msg.payload["result"]["ok"].as_bool();
                    let tool_executed = res["executed"].as_bool() == Some(true)
                        || res["execution"]["executed"].as_bool() == Some(true);
                    if st_str == "error" || res_ok == Some(false) {
                        // Only count non-executed failures (arm_moved=false / planning/collision deadlocks)
                        // toward the stuck-tool circuit breaker; executed wrist refinements or close_lift
                        // empty-grasp retries must NEVER trigger the false "arm did not move" fuse!
                        if !tool_executed {
                            if last_failed_tool.as_deref() == Some(tool_nm) {
                                consecutive_tool_fails += 1;
                            } else {
                                last_failed_tool = Some(tool_nm.to_string());
                                consecutive_tool_fails = 1;
                            }
                            let max_fails = self
                                .config
                                .read()
                                .await
                                .max_consecutive_tool_fails
                                .clamp(1, 50);
                            let warn_threshold = (max_fails / 2).max(2);
                            if consecutive_tool_fails >= warn_threshold {
                                let guard_msg = if consecutive_tool_fails >= max_fails {
                                    format!(
                                        "【熔断警告】工具 `{tool_nm}` 已连续失败 {consecutive_tool_fails}/{max_fails} 次，机械臂未产生有效动作！禁止继续重试，请立刻调用 finish_task(status='blocked') 如实向用户汇报具体阻塞原因（obstacle_direction/error）。"
                                    )
                                } else {
                                    format!(
                                        "【防死循环提醒】工具 `{tool_nm}` 已连续失败 {consecutive_tool_fails}/{max_fails} 次（arm_moved=false，手臂停在原位未动！）。禁止用相似参数原地重试，也不要误以为手臂已抬起去开合夹爪；请认真阅读 error/obstacle_direction/suggestion，采取截然不同的策略（例如切回腰间准备姿 ready_pick、换另一只手臂、改用水平 approach='front'/'inward'/'outward'，或平移避开侧墙）。"
                                    )
                                };
                                if let Some(obj) = enriched_payload
                                    .get_mut("result")
                                    .and_then(Value::as_object_mut)
                                {
                                    obj.insert("_agent_loop_guard".into(), json!(guard_msg));
                                }
                            }
                        } else {
                            // Physical motion actually executed -> clear non-moving deadlock counter
                            last_failed_tool = None;
                            consecutive_tool_fails = 0;
                        }
                    } else if matches!(
                        tool_nm,
                        "x2_ik_run_grasp"
                            | "x2_ik_run_place"
                            | "x2_arm_reach_pose"
                            | "x2_locomotion_move"
                            | "x2_base_move_relative"
                            | "x2_approach_target"
                            | "x2_reset_neutral_stand"
                    ) {
                        last_failed_tool = None;
                        consecutive_tool_fails = 0;
                    }
                    self.memory
                        .append_session_event(&msg.kind, enriched_payload)
                        .await;
                    pending_tool_calls = pending_tool_calls.saturating_sub(1);
                    if pending_tool_calls > 0 {
                        // Wait for all parallel tool calls in this step to complete before calling LLM again
                        continue;
                    }
                }
                _ => continue,
            }

            if msg.kind != "action_result" {
                self.memory
                    .append_session_event(&msg.kind, msg.payload.clone())
                    .await;
            }
            let _ = self.memory.maybe_compact_session_only().await;

            let cfg = self.config.read().await.clone();
            let max_steps = cfg.max_steps_per_turn.clamp(1, 500);

            steps_in_turn += 1;
            let active_task = self.memory.active_task_snapshot().await;
            let active_tid = active_task
                .as_ref()
                .and_then(|t| t["task_id"].as_str().map(str::to_string));

            if steps_in_turn > max_steps {
                let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                let summary = format!("达到单轮最大步数上限 ({max_steps} 步)，已自动停止");
                let outcome = json!({
                    "status": "max_steps_reached",
                    "reason": "reached_max_steps_auto_finish",
                    "steps": max_steps,
                    "max_steps": max_steps,
                    "duration_ms": dur,
                    "summary": summary,
                });
                if let Some(finished) = self.memory.finish_task(outcome.clone()).await {
                    self.extractor.schedule_post_task(finished);
                }
                self.audit.log(
                    "WARN",
                    "system",
                    "task_max_steps_reached",
                    active_tid.as_deref(),
                    &summary,
                    outcome.clone(),
                );
                self.set_turn_status(TurnRuntimeStatus {
                    route: Some("classic".into()),
                    phase: "finished".into(),
                    step: max_steps,
                    max_steps,
                    task_id: active_tid.clone(),
                    model_id: turn_model_id.clone(),
                    current_tool: None,
                    started_ms: turn_started_ms,
                    updated_ms: now_unix_ms(),
                    duration_ms: dur,
                    reason: Some("max_steps_reached".into()),
                    summary: Some(summary),
                })
                .await;
                turn_started_ms = None;
                turn_active = false;
                pending_tool_calls = 0;
                self.emit(
                    "task_finished",
                    json!({ "task_id": active_tid, "outcome": outcome }),
                );
                let _ = self.bus.dispatch_next_task_if_any().await;
                continue;
            }

            let dry_run = turn_dry_run.unwrap_or(cfg.dry_run_default);

            let Some(profile) = cfg.resolve_model(turn_model_id.as_deref()) else {
                let err = "no_model_configured: 请先在「Agent 配置」页面添加至少一个模型";
                self.memory
                    .append_session_event("llm_error", json!({ "error": err }))
                    .await;
                self.set_turn_status(TurnRuntimeStatus {
                    route: Some("classic".into()),
                    phase: "error".into(),
                    step: steps_in_turn,
                    max_steps,
                    task_id: active_tid.clone(),
                    model_id: None,
                    current_tool: None,
                    started_ms: turn_started_ms,
                    updated_ms: now_unix_ms(),
                    duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                    reason: Some("no_model_configured".into()),
                    summary: Some(err.into()),
                })
                .await;
                turn_started_ms = None;
                self.emit(
                    "agent_error",
                    json!({ "task_id": active_tid, "error": err }),
                );
                self.memory.clear_active_task().await;
                let _ = self.bus.dispatch_next_task_if_any().await;
                continue;
            };

            let thinking_level = turn_thinking
                .clone()
                .unwrap_or_else(|| profile.default_thinking_level.clone());

            self.set_turn_status(TurnRuntimeStatus {
                route: Some("classic".into()),
                phase: "thinking".into(),
                step: steps_in_turn,
                max_steps,
                task_id: active_tid.clone(),
                model_id: Some(profile.id.clone()),
                current_tool: None,
                started_ms: turn_started_ms,
                updated_ms: now_unix_ms(),
                duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                reason: None,
                summary: Some(format!("模型 {} 思考决策中…", profile.id)),
            })
            .await;

            let mut loaded_skill_paths = self.memory.loaded_skill_paths().await;
            let (active_skill_name, active_skill_path, active_skill_sop, skill_index_prompt, tool_schemas) = {
                let reg = self.skills.read().await;
                let matched = reg.match_active_skill(active_task.as_ref(), Some(&last_user_text));
                let matched_path = matched.map(|s| {
                    let dir_name = s
                        .dir
                        .file_name()
                        .and_then(|n| n.to_str())
                        .unwrap_or(s.meta.name.as_str());
                    format!("{dir_name}/SKILL.md")
                });
                if active_task.is_some() {
                    if let Some(ref mp) = matched_path {
                        if !loaded_skill_paths.contains(mp) {
                            loaded_skill_paths.push(mp.clone());
                        }
                    }
                }
                (
                    matched.map(|s| s.meta.name.clone()),
                    matched_path,
                    matched.map(|s| s.body.clone()),
                    reg.skill_index_prompt_with_loaded(&loaded_skill_paths),
                    reg.tool_schemas(),
                )
            };

            // Do NOT force `UPPERBODY_REMOTE_SPLIT` / `ready_pick` on step 1 before knowing target distance:
            // raising forearms in front of the chest E1R LiDAR creates a 0.23m self-occlusion false obstacle
            // and blocks walking closer when the target is > 0.54m away. Locate in STAND_DEFAULT first,
            // walk into reach (0.38..0.44m) via `x2_locomotion_move` if needed, then enter `ready_pick`.

            let vision_labels = tokio::select! {
                biased;
                _ = wait_epoch_advanced(&mut epoch_rx, active_epoch) => {
                    turn_active = false;
                    pending_tool_calls = 0;
                    continue;
                }
                v = self.capture_live_visual_obs(
                    &cfg,
                    &profile,
                    last_active_arm.as_deref(),
                    active_observer_arm.as_deref(),
                    active_task.is_some(),
                    last_locate_anchor.as_ref(),
                ) => v,
            };

            let visual_window = if cfg.vision_context.enabled && profile.supports_vision {
                cfg.vision_context.history_window_frames.clamp(1, 6)
            } else {
                0
            };

            let mut prompt_bundle = self
                .memory
                .build_agent_prompt_with_vision(active_skill_sop.as_deref(), visual_window)
                .await;
            if !skill_index_prompt.is_empty() {
                prompt_bundle["skill_index"] = json!(skill_index_prompt);
            }

            let opts = StepOptions {
                thinking_level: thinking_level.clone(),
                max_output_tokens: profile.max_output_tokens,
                action_only_mode: cfg.action_only_mode,
                force_tool_choice: false,
            };

            // Cancellable LLM inference: any P0 interrupt drops this future and kills curl immediately.
            let step_res = tokio::select! {
                biased;
                _ = wait_epoch_advanced(&mut epoch_rx, active_epoch) => {
                    self.audit.log(
                        "WARN",
                        "llm",
                        "llm_aborted_by_preempt",
                        active_tid.as_deref(),
                        format!("在途 LLM 推理已被急停打断并中止 (epoch {active_epoch})"),
                        json!({ "model_id": profile.id, "step": steps_in_turn, "epoch": active_epoch }),
                    );
                    turn_active = false;
                    pending_tool_calls = 0;
                    continue;
                }
                r = self.llm.step(&profile, &cfg.system_prompt, &prompt_bundle, &tool_schemas, &opts) => r,
            };

            if self.bus.current_epoch() != active_epoch {
                turn_active = false;
                pending_tool_calls = 0;
                continue;
            }

            let reply = match step_res {
                Ok(r) => r,
                Err(err) => {
                    let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                    self.memory
                        .append_session_event("llm_error", json!({ "error": err }))
                        .await;
                    self.audit.record(
                        "llm_error",
                        active_tid.as_deref(),
                        json!({ "model_id": profile.id, "error": err }),
                    );
                    self.set_turn_status(TurnRuntimeStatus {
                        route: Some("classic".into()),
                        phase: "error".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: active_tid.clone(),
                        model_id: Some(profile.id.clone()),
                        current_tool: None,
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: dur,
                        reason: Some("llm_error".into()),
                        summary: Some(err.clone()),
                    })
                    .await;
                    turn_started_ms = None;
                    turn_active = false;
                    pending_tool_calls = 0;
                    self.emit(
                        "agent_error",
                        json!({
                            "task_id": active_tid,
                            "model_id": profile.id,
                            "model": profile.model,
                            "error": err,
                        }),
                    );
                    self.memory.clear_active_task().await;
                    let _ = self.bus.dispatch_next_task_if_any().await;
                    continue;
                }
            };

            let tool_names: Vec<&str> = reply.tool_calls.iter().map(|t| t.name.as_str()).collect();
            let is_chat_reply = reply.tool_calls.is_empty();

            // 1) Pure conversational turn (no tool calls): reply naturally and mark turn finished cleanly.
            if is_chat_reply {
                let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                self.audit.log(
                    "INFO",
                    "llm",
                    "llm_step",
                    active_tid.as_deref(),
                    format!(
                        "模型 {} 普通对话回复 ({}ms, CoT={}): {}",
                        reply.model_id,
                        reply.latency_ms,
                        reply.thinking_level.as_str(),
                        reply.text.chars().take(80).collect::<String>()
                    ),
                    json!({
                        "model_id": reply.model_id,
                        "model": reply.model_name,
                        "thinking_level": reply.thinking_level.as_str(),
                        "latency_ms": reply.latency_ms,
                        "mode": "chat",
                        "step": steps_in_turn,
                        "tool_calls": [],
                        "text_preview": reply.text.chars().take(200).collect::<String>(),
                        "reasoning_len": reply.reasoning.as_ref().map(|s| s.len()).unwrap_or(0),
                        "usage": reply.usage,
                    }),
                );

                if !reply.text.is_empty() {
                    self.memory
                        .append_session_event(
                            "assistant_reply",
                            json!({ "text": reply.text, "model_id": reply.model_id }),
                        )
                        .await;
                    self.emit(
                        "agent_reply",
                        json!({
                            "kind": "chat",
                            "task_id": active_tid,
                            "model_id": reply.model_id,
                            "model": reply.model_name,
                            "thinking_level": reply.thinking_level.as_str(),
                            "latency_ms": reply.latency_ms,
                            "text": reply.text,
                            "reasoning_preview": reply.reasoning.as_ref().map(|r| r.chars().take(280).collect::<String>()),
                            "vision_frames": vision_labels,
                            "vision_window": visual_window,
                            "action_only": false,
                        }),
                    );
                }

                let was_active_task = active_tid.is_some();
                if let Some(finished) = self
                    .memory
                    .finish_task(json!({
                        "status": "completed",
                        "steps": steps_in_turn,
                        "duration_ms": dur,
                        "summary": reply.text.chars().take(120).collect::<String>()
                    }))
                    .await
                {
                    self.extractor.schedule_post_task(finished);
                }

                let outcome = json!({
                    "status": "completed",
                    "kind": if was_active_task { "task_with_reply" } else { "chat" },
                    "steps": steps_in_turn,
                    "duration_ms": dur,
                    "summary": if was_active_task { "任务已结束" } else { "本轮对话已结束" },
                });
                self.set_turn_status(TurnRuntimeStatus {
                    route: Some("classic".into()),
                    phase: "finished".into(),
                    step: steps_in_turn,
                    max_steps,
                    task_id: active_tid.clone(),
                    model_id: Some(reply.model_id.clone()),
                    current_tool: None,
                    started_ms: turn_started_ms,
                    updated_ms: now_unix_ms(),
                    duration_ms: dur,
                    reason: Some(if was_active_task { "completed" } else { "chat_completed" }.into()),
                    summary: Some(if was_active_task {
                        format!("任务已完成（共 {steps_in_turn} 步）")
                    } else {
                        "本轮对话已结束".into()
                    }),
                })
                .await;
                turn_started_ms = None;
                turn_active = false;
                pending_tool_calls = 0;
                self.emit(
                    "task_finished",
                    json!({ "task_id": active_tid, "outcome": outcome }),
                );
                let _ = self.bus.dispatch_next_task_if_any().await;
                continue;
            }

            // 2) Tool-calling turn
            let has_non_finish_tool = reply.tool_calls.iter().any(|tc| tc.name != "finish_task");
            let current_tid = if let Some(tid) = active_tid.clone() {
                Some(tid)
            } else if has_non_finish_tool {
                let tid = format!("task_{:08x}", rand::random::<u32>());
                let spec = json!({
                    "task_id": tid,
                    "goal": last_user_text,
                    "dry_run": dry_run,
                    "model_id": profile.id,
                    "thinking_level": thinking_level.as_str(),
                });
                self.memory.start_task(spec.clone()).await;
                self.emit("task_started", spec);
                Some(tid)
            } else {
                None
            };

            self.memory
                .append_session_event(
                    "assistant_tool_calls",
                    json!({
                        "text": if cfg.action_only_mode { "" } else { &reply.text },
                        "tool_calls": reply.tool_calls,
                    }),
                )
                .await;

            self.audit.log(
                "INFO",
                "llm",
                "llm_step",
                current_tid.as_deref(),
                format!(
                    "模型 {} 决策调用工具 (第 {}/{} 步, {}ms, CoT={}) -> {}",
                    reply.model_id,
                    steps_in_turn,
                    max_steps,
                    reply.latency_ms,
                    reply.thinking_level.as_str(),
                    tool_names.join(", ")
                ),
                json!({
                    "model_id": reply.model_id,
                    "model": reply.model_name,
                    "thinking_level": reply.thinking_level.as_str(),
                    "latency_ms": reply.latency_ms,
                    "step": steps_in_turn,
                    "max_steps": max_steps,
                    "skill": active_skill_name,
                    "mode": "tool_action",
                    "tool_calls": tool_names,
                    "concise_tool_output": cfg.action_only_mode,
                    "reasoning_len": reply.reasoning.as_ref().map(|s| s.len()).unwrap_or(0),
                    "usage": reply.usage,
                }),
            );

            self.emit(
                "llm_step",
                json!({
                    "task_id": current_tid,
                    "model_id": reply.model_id,
                    "model": reply.model_name,
                    "thinking_level": reply.thinking_level.as_str(),
                    "latency_ms": reply.latency_ms,
                    "step": steps_in_turn,
                    "max_steps": max_steps,
                    "skill": active_skill_name,
                    "action_only_mode": cfg.action_only_mode,
                    "tool_calls": tool_names,
                    "text": if cfg.action_only_mode { "" } else { &reply.text },
                    "reasoning_preview": reply.reasoning.as_ref().map(|r| r.chars().take(280).collect::<String>()),
                    "vision_frames": vision_labels,
                    "vision_window": visual_window,
                    "usage": reply.usage,
                }),
            );

            let mut finished_now = false;
            pending_tool_calls = reply
                .tool_calls
                .iter()
                .filter(|tc| tc.name != "finish_task")
                .count();
            for tc in reply.tool_calls {
                if self.bus.current_epoch() != active_epoch {
                    turn_active = false;
                    pending_tool_calls = 0;
                    break;
                }
                if finished_now {
                    break;
                }
                if tc.name == "list_skills" || tc.name == "read_skill" {
                    self.set_turn_status(TurnRuntimeStatus {
                        route: Some("classic".into()),
                        phase: "executing_tool".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: Some(tc.name.clone()),
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                        reason: None,
                        summary: Some(format!("读取技能库 {}…", tc.name)),
                    })
                    .await;
                    let (status, ui_res, history_res) = if tc.name == "list_skills" {
                        let reg = self.skills.read().await;
                        let v = reg.list_skills_json();
                        ("ok", v.clone(), v)
                    } else {
                        let req_path = tc.arguments["path"].as_str().unwrap_or("");
                        let read_res = {
                            let reg = self.skills.read().await;
                            reg.read_skill_json(req_path)
                        };
                        match read_res {
                            Ok(v) => {
                                let canon_path = v["path"].as_str().unwrap_or(req_path).to_string();
                                let content = v["content"].as_str().unwrap_or("");
                                let bytes = v["bytes"].as_u64().unwrap_or(content.len() as u64);
                                let skill_name = v["skill"].as_str().unwrap_or("").to_string();
                                let already_active = active_task.is_some()
                                    && active_skill_path.as_deref() == Some(canon_path.as_str());
                                let already_pinned = self.memory.is_skill_loaded(&canon_path).await;
                                if already_pinned || already_active {
                                    let dedup = json!({
                                        "ok": true,
                                        "path": canon_path,
                                        "skill": skill_name,
                                        "bytes": bytes,
                                        "already_loaded": true,
                                        "note": "该技能手册已驻留在当前会话系统上下文中，请直接依据手册执行动作，无需再次调用 read_skill。"
                                    });
                                    ("ok", dedup.clone(), dedup)
                                } else {
                                    self.memory.pin_loaded_skill(&canon_path, content).await;
                                    let compact = json!({
                                        "ok": true,
                                        "path": canon_path,
                                        "skill": skill_name,
                                        "bytes": bytes,
                                        "pinned_to_session": true,
                                        "note": "技能手册已加载并常驻本会话系统上下文（不会被会话压缩清除），后续直接执行即可，无需重复 read_skill。"
                                    });
                                    ("ok", v, compact)
                                }
                            }
                            Err(err) => {
                                let e = json!({ "ok": false, "error": err });
                                ("error", e.clone(), e)
                            }
                        }
                    };
                    self.audit.record(
                        "tool_call_result",
                        current_tid.as_deref(),
                        json!({
                            "call_id": tc.id,
                            "tool": tc.name,
                            "status": status,
                            "duration_ms": 1,
                            "args": tc.arguments,
                            "path": history_res.get("path").cloned().unwrap_or(Value::Null),
                            "bytes": history_res.get("bytes").cloned().unwrap_or(Value::Null),
                            "already_loaded": history_res.get("already_loaded").cloned().unwrap_or(Value::Bool(false)),
                            "pinned_to_session": history_res.get("pinned_to_session").cloned().unwrap_or(Value::Bool(false)),
                        }),
                    );
                    self.emit(
                        "tool_call_result",
                        json!({
                            "task_id": current_tid,
                            "call_id": tc.id,
                            "tool": tc.name,
                            "status": status,
                            "duration_ms": 1,
                            "args": tc.arguments,
                            "result": ui_res,
                        }),
                    );
                    let _ = self
                        .bus
                        .push_message_if_epoch(
                            Priority::P1ActionFeedback,
                            active_epoch,
                            "action_result",
                            json!({ "tool": tc.name, "call_id": tc.id, "status": status, "result": history_res }),
                            current_tid.clone(),
                        )
                        .await;
                } else if tc.name.starts_with("memory_") {
                    self.set_turn_status(TurnRuntimeStatus {
                        route: Some("classic".into()),
                        phase: "executing_tool".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: Some(tc.name.clone()),
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                        reason: None,
                        summary: Some(format!("查询记忆工具 {}…", tc.name)),
                    })
                    .await;
                    let res = self.memory.dispatch_read_tool(&tc.name, &tc.arguments).await;
                    self.emit(
                        "tool_call_result",
                        json!({
                            "task_id": current_tid,
                            "call_id": tc.id,
                            "tool": tc.name,
                            "status": "ok",
                            "duration_ms": 1,
                            "args": tc.arguments,
                            "result": res,
                        }),
                    );
                    let _ = self
                        .bus
                        .push_message_if_epoch(
                            Priority::P1ActionFeedback,
                            active_epoch,
                            "action_result",
                            json!({ "tool": tc.name, "call_id": tc.id, "result": res }),
                            current_tid.clone(),
                        )
                        .await;
                } else if tc.name == "finish_task" {
                    let dur = turn_started_ms.map(|s| now_unix_ms().saturating_sub(s));
                    let status_str = tc.arguments["status"]
                        .as_str()
                        .unwrap_or("completed")
                        .to_string();
                    let summary_str = tc.arguments["summary"]
                        .as_str()
                        .unwrap_or("任务已完成")
                        .to_string();
                    let mut outcome = tc.arguments.clone();
                    outcome["steps"] = json!(steps_in_turn);
                    outcome["duration_ms"] = json!(dur);
                    self.emit(
                        "tool_call_result",
                        json!({
                            "task_id": current_tid,
                            "call_id": tc.id,
                            "tool": "finish_task",
                            "status": "ok",
                            "duration_ms": 0,
                            "args": tc.arguments,
                            "result": { "ok": true },
                        }),
                    );
                    // Persist matching action_result so the next turn in this session never has a
                    // dangling function_call without function_call_output (OpenAI Responses HTTP 400).
                    self.memory
                        .append_session_event(
                            "action_result",
                            json!({
                                "call_id": tc.id,
                                "tool": "finish_task",
                                "status": "ok",
                                "result": {
                                    "ok": true,
                                    "status": status_str,
                                    "summary": summary_str,
                                },
                            }),
                        )
                        .await;
                    if let Some(finished) = self.memory.finish_task(outcome.clone()).await {
                        self.extractor.schedule_post_task(finished);
                    }
                    self.audit.log(
                        "INFO",
                        "system",
                        "task_finished",
                        current_tid.as_deref(),
                        format!(
                            "任务结束 (共 {steps_in_turn} 步): status={status_str} summary={summary_str}"
                        ),
                        outcome.clone(),
                    );
                    self.set_turn_status(TurnRuntimeStatus {
                        route: Some("classic".into()),
                        phase: "finished".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: None,
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: dur,
                        reason: Some(status_str),
                        summary: Some(summary_str),
                    })
                    .await;
                    turn_started_ms = None;
                    turn_active = false;
                    pending_tool_calls = 0;
                    last_active_arm = None;
                    active_observer_arm = None;
                    last_locate_anchor = None;
                    self.emit(
                        "task_finished",
                        json!({ "task_id": current_tid, "outcome": outcome }),
                    );
                    finished_now = true;
                } else {
                    if let Some(arm) = tc.arguments["arm"]
                        .as_str()
                        .or_else(|| tc.arguments["active_arm"].as_str())
                        .filter(|a| *a == "left" || *a == "right")
                    {
                        last_active_arm = Some(arm.to_string());
                    } else if tc.arguments["left_claw"].is_number()
                        && !tc.arguments["right_claw"].is_number()
                    {
                        last_active_arm = Some("left".into());
                    } else if tc.arguments["right_claw"].is_number()
                        && !tc.arguments["left_claw"].is_number()
                    {
                        last_active_arm = Some("right".into());
                    }
                    self.set_turn_status(TurnRuntimeStatus {
                        route: Some("classic".into()),
                        phase: "executing_tool".into(),
                        step: steps_in_turn,
                        max_steps,
                        task_id: current_tid.clone(),
                        model_id: Some(reply.model_id.clone()),
                        current_tool: Some(tc.name.clone()),
                        started_ms: turn_started_ms,
                        updated_ms: now_unix_ms(),
                        duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
                        reason: None,
                        summary: Some(format!("正在执行 {}…", tc.name)),
                    })
                    .await;
                    // Auto-populate local support_z_m & object_extents_m from latest 3D localization anchor
                    // when LLM invokes x2_ik_run_grasp without specifying them explicitly.
                    let mut tool_args = tc.arguments;
                    if tc.name == "x2_ik_run_grasp" {
                        if let (Some(anc), Some(obj)) = (last_locate_anchor.as_ref(), tool_args.as_object_mut()) {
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
                    self.executor
                        .spawn_tool(
                            tc.id,
                            tc.name,
                            tool_args,
                            current_tid.clone(),
                            dry_run,
                            Some(profile.id.clone()),
                            active_epoch,
                        )
                        .await;
                }
            }

            if finished_now {
                let _ = self
                    .memory
                    .close_dangling_tool_calls("skipped_on_finish", "turn_finished")
                    .await;
                let _ = self.bus.dispatch_next_task_if_any().await;
            }
        }
    }

    /// Automatically move into waist-level retracted-elbow horizontal neutral pose (`READY_PICK_ARM_POSE`)
    /// at the beginning of a grasping task so both arms sit safely at waist height with wrist D405 facing forward.
    #[allow(dead_code)]
    async fn ensure_waist_ready_start_pose(
        &self,
        task_id: Option<&str>,
        model_id: &str,
        turn_started_ms: Option<u64>,
        max_steps: usize,
    ) -> Option<String> {
        use edge_core::x2::{
            ARM_JOINT_NAMES, READY_PICK_ARM_POSE, X2Mode, X2ModeRequest, X2UpperBodyPreset,
            X2UpperBodyTargetRequest,
        };

        let cc = self.executor.control_core();
        let caps = cc.get_capabilities().await.ok()?;
        if caps["runtime_read_only"].as_bool().unwrap_or(true)
            || !caps["runtime_connected"].as_bool().unwrap_or(false)
            || !caps["execution_available"].as_bool().unwrap_or(false)
        {
            return None;
        }

        // Check if robot is already in upper_body_active AND close to waist-ready pose
        if let Ok(tel) = cc.get_telemetry().await {
            let state = tel["runtime"]["state"].as_str().unwrap_or("");
            if state == "upper_body_active" {
                if let Some(arr) = tel["joints"].as_array() {
                    let mut max_diff = 0.0_f64;
                    let mut matched = 0usize;
                    for (idx, jname) in ARM_JOINT_NAMES.iter().enumerate() {
                        if let Some(fb) = arr
                            .iter()
                            .find(|j| j["name"].as_str() == Some(*jname))
                            .and_then(|j| j["feedback"].as_f64())
                        {
                            max_diff = max_diff.max((fb - READY_PICK_ARM_POSE[idx]).abs());
                            matched += 1;
                        }
                    }
                    if matched == 14 && max_diff <= 0.30 {
                        return None;
                    }
                }
            }
        }

        self.set_turn_status(TurnRuntimeStatus {
            route: Some("classic".into()),
            phase: "executing_tool".into(),
            step: 1,
            max_steps,
            task_id: task_id.map(str::to_string),
            model_id: Some(model_id.to_string()),
            current_tool: Some("harness:ready_pick".into()),
            started_ms: turn_started_ms,
            updated_ms: now_unix_ms(),
            duration_ms: turn_started_ms.map(|s| now_unix_ms().saturating_sub(s)),
            reason: None,
            summary: Some("抓取任务起始：自动切入腰间后肘水平准备姿（ready_pick）…".into()),
        })
        .await;

        let mode_req = X2ModeRequest {
            request_id: format!("hrm_{:08x}", rand::random::<u32>()),
            mode: X2Mode::UpperBody,
        };
        if let Err(e) = cc.set_mode(&mode_req).await {
            self.audit.log(
                "WARN",
                "harness",
                "grasp_ready_pose_mode_failed",
                task_id,
                format!("抓取起始切入 upper_body 失败: {e}"),
                json!({ "error": e }),
            );
            return None;
        }

        let mode_deadline = tokio::time::Instant::now() + std::time::Duration::from_millis(3500);
        while tokio::time::Instant::now() < mode_deadline {
            if let Ok(tel) = cc.get_telemetry().await {
                if tel["runtime"]["state"].as_str() == Some("upper_body_active")
                    || tel["mc"]["action_desc"].as_str() == Some("UPPERBODY_REMOTE_SPLIT")
                {
                    break;
                }
            }
            tokio::time::sleep(std::time::Duration::from_millis(120)).await;
        }

        let ub_req = X2UpperBodyTargetRequest {
            request_id: format!("hrp_{:08x}", rand::random::<u32>()),
            arm_pos: None,
            head_pos: None,
            left_claw: Some(1.0),
            right_claw: Some(1.0),
            preset: Some(X2UpperBodyPreset::ReadyPick),
            max_vel_rad_s: Some(0.55),
        };
        if let Err(e) = cc.send_upper_body_target(&ub_req).await {
            self.audit.log(
                "WARN",
                "harness",
                "grasp_ready_pose_target_failed",
                task_id,
                format!("抓取起始下发腰间准备姿失败: {e}"),
                json!({ "error": e }),
            );
            return None;
        }

        self.emit(
            "manipulation_op",
            json!({
                "task_id": task_id,
                "arm": "both",
                "api": "POST /v1/x2/upper_body/target",
                "stage": "harness_ready_pick",
                "preset": "ready_pick",
                "semantic_state": "positioning_waist_ready",
            }),
        );

        let settle_deadline = tokio::time::Instant::now() + std::time::Duration::from_millis(2800);
        while tokio::time::Instant::now() < settle_deadline {
            tokio::time::sleep(std::time::Duration::from_millis(160)).await;
            if let Ok(tel) = cc.get_telemetry().await {
                if let Some(arr) = tel["joints"].as_array() {
                    let mut max_diff = 0.0_f64;
                    let mut matched = 0usize;
                    for (idx, jname) in ARM_JOINT_NAMES.iter().enumerate() {
                        if let Some(fb) = arr
                            .iter()
                            .find(|j| j["name"].as_str() == Some(*jname))
                            .and_then(|j| j["feedback"].as_f64())
                        {
                            max_diff = max_diff.max((fb - READY_PICK_ARM_POSE[idx]).abs());
                            matched += 1;
                        }
                    }
                    if matched == 14 && max_diff <= 0.16 {
                        break;
                    }
                }
            }
        }

        let note = "Harness 已在抓取任务起始阶段自动切入「腰间后肘水平准备姿 (ready_pick)」并张开双爪，腕部 D405 正视前方桌面；请直接执行纯双目 x2_ik_locate_target 并采用水平直进 approach='front' 抓取（勿走 top_down）。".to_string();
        self.audit.log(
            "INFO",
            "harness",
            "grasp_waist_ready_prepared",
            task_id,
            &note,
            json!({ "preset": "ready_pick" }),
        );
        Some(note)
    }

    /// Capture fresh multi-camera visual snapshot right before every LLM inference step.
    /// Returns concise camera labels attached to the step (empty if disabled or non-vision model).
    async fn capture_live_visual_obs(
        &self,
        cfg: &AgentConfig,
        profile: &ModelProfile,
        active_arm: Option<&str>,
        observer_arm: Option<&str>,
        has_active_task: bool,
        last_locate_anchor: Option<&LocalizationAnchor>,
    ) -> Vec<String> {
        let vc = &cfg.vision_context;
        if !vc.enabled || !profile.supports_vision {
            return Vec::new();
        }

        let tel = self.executor.control_core().get_telemetry().await.ok();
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
        let head_yaw = joint_map.get("head_yaw_joint").copied().unwrap_or(0.0);
        let head_pitch = joint_map.get("head_pitch_joint").copied().unwrap_or(0.0);
        let left_claw = joint_map.get("left_claw_joint").copied();
        let right_claw = joint_map.get("right_claw_joint").copied();
        let left_tcp_z = load_persisted_tcp_z_m("left");
        let right_tcp_z = load_persisted_tcp_z_m("right");
        let left_tcp = compute_x2_tcp_base_m_with_offset(&joint_map, "left", left_tcp_z);
        let right_tcp = compute_x2_tcp_base_m_with_offset(&joint_map, "right", right_tcp_z);

        let bev_val = self.executor.control_core().get_lidar_bev().await.ok();
        let lidar_nearest_val = tel
            .as_ref()
            .and_then(|t| t.get("lidar"))
            .and_then(|l| l.get("nearest_m"))
            .filter(|v| v.is_object())
            .cloned()
            .or_else(|| {
                bev_val
                    .as_ref()
                    .and_then(|b| b.get("nearest_m"))
                    .filter(|v| v.is_object())
                    .cloned()
            });
        let floor_nearest_val = bev_val
            .as_ref()
            .and_then(|b| b.get("floor_nearest_m"))
            .filter(|v| v.is_object())
            .cloned();

        // Focus GPT's visual context on high-value manipulation cameras:
        // `front_center` (room overview) + `rgbd_rgb` (42° downward top-down view of tabletop & grippers)
        // + zoomed `rgbd_rgb_zoom*` when arm is raised + both wrist D405 macro cameras.
        // Drop legacy horizontal fisheye `stereo_left`/`stereo_right` from persisted configs so they
        // don't dilute attention or cut off near tabletops.
        let mut cameras: Vec<String> = Vec::new();
        let push_unique = |list: &mut Vec<String>, cam: &str| {
            if !list.iter().any(|c| c == cam) {
                list.push(cam.to_string());
            }
        };
        push_unique(&mut cameras, "front_center");
        push_unique(&mut cameras, "rgbd_rgb");
        for cam in &vc.cameras {
            if cam != "stereo_left" && cam != "stereo_right" {
                push_unique(&mut cameras, cam);
            }
        }

        if vc.include_active_wrist {
            // During upper-body manipulation, attach a 2.0x top-down RGB-D workspace zoom right
            // alongside the wrist D405 views so GPT has unmistakable X/Y (top-down) + Z/Y (wrist)
            // closed-loop visual feedback with zero hand-eye calibration dependency.
            if runtime_state == "upper_body_active" || active_arm.is_some() {
                match active_arm {
                    Some("right") => push_unique(&mut cameras, "rgbd_rgb_zoom_right"),
                    Some("left") => push_unique(&mut cameras, "rgbd_rgb_zoom_left"),
                    _ => push_unique(&mut cameras, "rgbd_rgb_zoom"),
                }
            }
            // Always attach BOTH wrist D405 cameras (active arm first) so the VLM has full
            // first-person close-range visibility on every manipulation/reasoning step.
            match active_arm {
                Some("right") => {
                    push_unique(&mut cameras, "wrist_right_rgb");
                    push_unique(&mut cameras, "wrist_left_rgb");
                }
                _ if has_active_task || active_arm.is_some() || runtime_state == "upper_body_active" => {
                    push_unique(&mut cameras, "wrist_left_rgb");
                    push_unique(&mut cameras, "wrist_right_rgb");
                }
                _ => {
                    push_unique(&mut cameras, "wrist_left_rgb");
                    push_unique(&mut cameras, "wrist_right_rgb");
                }
            }
        }

        let obs_overlay_data = observer_arm.and_then(|oa| {
            let active_tcp = if oa == "left" { right_tcp } else { left_tcp };
            compute_x2_observer_overlay(&joint_map, oa, active_tcp)
        });
        let obs_cam_name = observer_arm.map(|oa| format!("wrist_{oa}_rgb"));
        let snap_overlay = match (&obs_cam_name, &obs_overlay_data) {
            (Some(cam), Some(ov)) => Some((
                cam.as_str(),
                Some(ov.axes_param.as_str()),
                ov.tcp_param.as_deref(),
            )),
            _ => None,
        };

        let snap = match self
            .executor
            .control_core()
            .get_llm_vision_snapshot_with_overlay(
                &cameras,
                vc.max_width,
                vc.coord_grid_overlay,
                true,
                snap_overlay,
            )
            .await
        {
            Ok(v) => v,
            Err(err) => {
                self.audit.log(
                    "WARN",
                    "vision",
                    "vision_snapshot_failed",
                    None,
                    format!("拉取实时视觉快照失败，本步降级为纯文本: {err}"),
                    json!({ "cameras": cameras, "error": err }),
                );
                return Vec::new();
            }
        };

        let Some(frames) = snap["frames"].as_array().filter(|a| !a.is_empty()) else {
            return Vec::new();
        };

        let mut labels = Vec::with_capacity(frames.len());
        let mut cam_notes = Vec::with_capacity(frames.len());
        for (idx, f) in frames.iter().enumerate() {
            let cid = f["camera"].as_str().unwrap_or("cam");
            let grid = f["coord_grid"].as_bool().unwrap_or(false);
            let w = f["width"].as_u64().unwrap_or(0);
            let h = f["height"].as_u64().unwrap_or(0);
            let active_tag = match (cid, active_arm, observer_arm) {
                ("wrist_left_rgb", _, Some("left")) | ("wrist_right_rgb", _, Some("right")) => {
                    "【副手第三视角侧视观察眼】"
                }
                ("wrist_left_rgb", Some("left"), _) | ("wrist_right_rgb", Some("right"), _) => {
                    "[当前操作手] "
                }
                _ => "",
            };
            let is_obs_this = obs_cam_name.as_deref() == Some(cid);
            let note = match cid {
                "front_center" => format!(
                    "图{}=front_center({w}x{h} 头部平视全局观察, 用于找远处目标与看房间布局)",
                    idx + 1
                ),
                "rgbd_rgb" => format!(
                    "图{}=rgbd_rgb({w}x{h} 【主俯视操作眼】头部42°下倾俯视全貌，可同时看清近处桌面/纸箱、目标物体与左右双爪；画面上=+X(前)、下=-X(后/胸口)、左=+Y(左)、右=-Y(右))",
                    idx + 1
                ),
                "rgbd_rgb_zoom" | "rgbd_rgb_zoom_right" | "rgbd_rgb_zoom_left" => format!(
                    "图{}={cid}({w}x{h} 【主俯视工作区2.0x特写】已裁去胸口边框并放大桌面与夹爪，专门用来精准判断夹爪手指与目标的水平前后(±X)和左右(±Y)相对位置)",
                    idx + 1
                ),
                "front_center_zoom" | "front_center_zoom_right" | "front_center_zoom_left" => format!(
                    "图{}={cid}({w}x{h} 头部前视局部放大)",
                    idx + 1
                ),
                "wrist_left_rgb" if is_obs_this => format!(
                    "图{}=wrist_left_rgb({active_tag}{w}x{h} 已叠加红+X/绿+Y/蓝+Z坐标轴与右主手青色TCP准星；可直接调 x2_wrist_measure_gap 用D405 0.1mm深度测出目标与主手指尖的3D差值)",
                    idx + 1
                ),
                "wrist_right_rgb" if is_obs_this => format!(
                    "图{}=wrist_right_rgb({active_tag}{w}x{h} 已叠加红+X/绿+Y/蓝+Z坐标轴与左主手青色TCP准星；可直接调 x2_wrist_measure_gap 用D405 0.1mm深度测出目标与主手指尖的3D差值)",
                    idx + 1
                ),
                "wrist_left_rgb" => format!(
                    "图{}=wrist_left_rgb({active_tag}{w}x{h} 左夹爪D405平视微距, 画面下方伸出真实两根黑色夹爪手指；用于判断高度差(±Z)和目标是否居中在两指开口之间)",
                    idx + 1
                ),
                "wrist_right_rgb" => format!(
                    "图{}=wrist_right_rgb({active_tag}{w}x{h} 右夹爪D405平视微距, 画面下方伸出真实两根黑色夹爪手指；用于判断高度差(±Z)和目标是否居中在两指开口之间)",
                    idx + 1
                ),
                other => format!("图{}={other}({w}x{h})", idx + 1),
            };
            cam_notes.push(note);
            labels.push(if grid { format!("{cid}(grid)") } else { cid.to_string() });
        }

        let claws_str = format!(
            "L={}, R={}",
            left_claw.map(|v| format!("{v:.2}")).unwrap_or_else(|| "-".into()),
            right_claw.map(|v| format!("{v:.2}")).unwrap_or_else(|| "-".into()),
        );
        let fmt_tcp = |tcp: Option<[f64; 3]>| -> String {
            match tcp {
                Some([x, y, z]) => format!("[{x:.3},{y:.3},{z:.3}]m"),
                None => "unknown".into(),
            }
        };
        let fmt_lidar_val = |k: &str| -> String {
            lidar_nearest_val
                .as_ref()
                .and_then(|o| o.get(k))
                .and_then(|v| v.as_f64())
                .filter(|v| v.is_finite())
                .map(|v| format!("{v:.2}"))
                .unwrap_or_else(|| "-".into())
        };
        let lidar_str = format!(
            "F={}, L={}, R={}, B={}",
            fmt_lidar_val("front"),
            fmt_lidar_val("left"),
            fmt_lidar_val("right"),
            fmt_lidar_val("rear"),
        );
        let floor_str = match floor_nearest_val.as_ref() {
            Some(fl) if !fl["stale"].as_bool().unwrap_or(true) => {
                if fl["dropoff"].as_bool().unwrap_or(false) {
                    "⚠落差/台阶!".to_string()
                } else {
                    let cf = fl["corridor_front"]
                        .as_f64()
                        .or_else(|| fl["front"].as_f64());
                    match cf {
                        Some(v) if v.is_finite() => format!("{v:.2}m"),
                        _ => "空旷".to_string(),
                    }
                }
            }
            _ => "—".to_string(),
        };
        let arm_self_occ_hint = if runtime_state == "upper_body_active" {
            "（注意：当前抬臂态下 chest_lidar 前向 <0.45m 多为自身前臂遮挡，前方真实地面空旷度请看 floor_rgbd_corridor；调用 x2_base_move_relative / x2_approach_target 会自动先收臂回 stand 再检测障碍）"
        } else {
            ""
        };
        let floor_corridor_m = floor_nearest_val.as_ref().and_then(|fl| {
            if fl["stale"].as_bool().unwrap_or(true) {
                None
            } else {
                fl["corridor_front"]
                    .as_f64()
                    .or_else(|| fl["front"].as_f64())
                    .filter(|v| v.is_finite())
            }
        });
        let eff_active_arm = active_arm.or_else(|| {
            last_locate_anchor.and_then(|a| a.arm.as_deref())
        });
        let eff_active_tcp = match eff_active_arm {
            Some("left") => left_tcp,
            Some("right") => right_tcp,
            _ => right_tcp.or(left_tcp),
        };
        let tcp_to_target: Option<([f64; 3], f64)> = match (eff_active_tcp, last_locate_anchor) {
            (Some(tcp), Some(anc)) => {
                let dx = anc.target_base_m[0] - tcp[0];
                let dy = anc.target_base_m[1] - tcp[1];
                let dz = anc.target_base_m[2] - tcp[2];
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                Some(([dx, dy, dz], dist))
            }
            _ => None,
        };
        let tcp_z_vs_3d_hint = match (eff_active_tcp, last_locate_anchor) {
            (Some(tcp), Some(anc)) => {
                let mut parts: Vec<String> = Vec::new();
                if let Some([zlo, zhi]) = anc.side_grasp_z_band_m {
                    let z_status = if tcp[2] > zhi {
                        format!("偏高{:+.1}cm（建议降Z进腰部带）", (tcp[2] - zhi) * 100.0)
                    } else if tcp[2] < zlo {
                        format!("偏低{:+.1}cm（建议抬Z防刮面）", (tcp[2] - zlo) * 100.0)
                    } else {
                        "已落入推荐腰部Z带内✓".to_string()
                    };
                    parts.push(format!(
                        "当前TCP_Z={:.3}m vs 推荐侧抓Z带[{:.3}..{:.3}]m -> {}",
                        tcp[2], zlo, zhi, z_status
                    ));
                }
                if let Some(sz) = anc.support_surface_z_m {
                    parts.push(format!("离局部支撑面{:+.1}cm", (tcp[2] - sz) * 100.0));
                }
                if parts.is_empty() {
                    String::new()
                } else {
                    format!("【3D高度标尺: {}】", parts.join(" | "))
                }
            }
            _ => String::new(),
        };

        let stage_routing_hint = if let Some(oa) = observer_arm {
            format!(
                "[定位阶段建议: Stage-3B 副手侧视包络确认] 副手 wrist_{oa}_rgb 已就位（主手重力前馈已锁定不下坠）。{tcp_z_vs_3d_hint}请对照副手侧视与操作手双指画面，结合物体3D占据空间自主定夺将物体质心送入 OmniPicker 两指指腹中心（指深~7cm）所需的最终 delta_base，一步包住目标最宽处后 close_lift。"
            )
        } else if runtime_state == "upper_body_active"
            && tcp_to_target.map(|(_, d)| d < 0.18).unwrap_or(false)
        {
            let ([dx, dy, dz], dist) = tcp_to_target.unwrap();
            let arm_nm = eff_active_arm.unwrap_or("right");
            format!(
                "[定位阶段建议: Stage-3A 大模型主导质心包络推进] TCP 距上次3D中心锚点 Δ=[{:+.0},{:+.0},{:+.0}]mm (|Δ|={:.0}mm)。{tcp_z_vs_3d_hint}请结合物体3D空间（支撑面/实测边界/推断框）与 rgbd_rgb_zoom* / wrist_{arm_nm}_rgb 真实黑色双指，由你自主定夺让物体质心落入两指指腹中心（有效指深~7cm）的最终 delta_base 并调用 x2_arm_reach_pose 一步包住目标（可按需用 x2_wrist_measure_gap(mode='active_self') 查 D405 表面直距，切勿再用头部重测）。",
                dx * 1000.0,
                dy * 1000.0,
                dz * 1000.0,
                dist * 1000.0,
            )
        } else if runtime_state == "upper_body_active" && eff_active_arm.is_some() {
            let arm_nm = eff_active_arm.unwrap_or("right");
            format!(
                "[定位阶段建议: Stage-3A 大模型主导质心包络推进] 当前处于抬臂态。{tcp_z_vs_3d_hint}请结合头部3D占据空间与 wrist_{arm_nm}_rgb 双指画面自主定夺最终 delta_base 包住物体质心（切勿在手臂遮挡视线时重测 x2_ik_locate_target）。"
            )
        } else if floor_corridor_m.map(|v| v <= 0.55).unwrap_or(false) && last_locate_anchor.is_some() {
            "[定位阶段建议: Stage-2B 双手准备姿入场] 已完成桌面3D空间定位，建议先调 x2_upper_body_preset(preset='ready_pick') 让双手进入腰间高位准备姿（或直接调 x2_ik_run_grasp(stage='pre_grasp')，底层也会自动先执行双手 ready_pick 再入场），确保双臂均高于桌面、避免单臂从垂落态起手受限或副手抬不起来。".to_string()
        } else if floor_corridor_m.map(|v| v <= 0.55).unwrap_or(false) {
            "[定位阶段建议: Stage-2 桌面3D空间定位入场] 优先在手臂下垂态用 x2_ik_locate_target(camera='rgbd_rgb', norm1000_point=..., norm1000_bbox=...) 估算物体3D占据空间（支撑面、实测边界、推断3D框与推荐侧抓Z带），再进入双手 ready_pick 准备姿并 pre_grasp 到位。".to_string()
        } else {
            "[定位阶段建议: Stage-1 远距导航] 优先用 x2_ik_locate_target(camera='front_center', ...) 测出远处目标 3D 坐标，再调用闭环停靠工具 x2_approach_target(target_base=..., standoff_x_m=0.46)（或 x2_base_move_relative）精准安全走近至抓取工作带，切勿盲估速度与时间。".to_string()
        };

        if let Some(anc) = last_locate_anchor {
            self.emit(
                "localization_anchor",
                json!({
                    "tool": "live_telemetry_sync",
                    "target_base_m": anc.target_base_m,
                    "support_surface_z_m": anc.support_surface_z_m,
                    "visible_3d_bounds_m": anc.visible_3d_bounds_m,
                    "inferred_3d_box_m": anc.inferred_3d_box_m,
                    "grasp_hints": anc.grasp_hints,
                    "source": anc.source,
                    "arm": eff_active_arm,
                    "observer_arm": observer_arm,
                    "active_tcp_base_m": eff_active_tcp,
                    "tcp_to_target_delta_m": tcp_to_target.map(|(d, _)| d),
                    "tcp_to_target_dist_m": tcp_to_target.map(|(_, dist)| dist),
                    "stage_hint": stage_routing_hint,
                    "conflict_warning": anc.conflict_warning,
                }),
            );
        }

        let locate_note = match last_locate_anchor {
            Some(loc) if runtime_state == "upper_body_active" => format!(
                "\n[上次 3D 定位锚点] {}（已抬臂时请结合上述3D占据空间与双指画面微调，切勿在手臂遮挡视线时反复头部重测）",
                loc.summary
            ),
            Some(loc) => format!("\n[上次 3D 定位锚点] {}", loc.summary),
            None => String::new(),
        };
        let observer_note = match (observer_arm, &obs_overlay_data) {
            (Some(oa), Some(ov)) => format!(
                "\n[GPT-Ada 副手第三视角激活] observer_arm={oa} (wrist_{oa}_rgb) | {} | 可直接调用 x2_wrist_measure_gap(mode='observer_side', observer_arm='{oa}', target_norm1000=[u,v], fingertip_norm1000=[u,v]) 用 D405 0.1mm 深度精确算出 delta_base。",
                ov.axis_summary_cn
            ),
            _ => String::new(),
        };
        let caption = format!(
            "[实时视觉观测 | mode={runtime_state} | head=(yaw={head_yaw:.2}, pitch={head_pitch:.2})rad | claws=({claws_str})]\n\
             [本体与激光雷达实测] left_tcp={} | right_tcp={} | chest_lidar_nearest=({lidar_str})m | floor_rgbd_corridor={floor_str}{arm_self_occ_hint}\n\
             {stage_routing_hint}\n\
             操控坐标系（base_link）：+X向前、-X向后、+Y向左、-Y向右、+Z向上、-Z向下。\n\
             - 阶段1/2（未伸臂）：调 `x2_ik_locate_target(camera='front_center' 或 'rgbd_rgb', norm1000_point, norm1000_bbox)` 测出局部支撑面 `support_surface_z_m`、实测前景点云 `visible_3d_bounds_m`、推断3D框 `inferred_3d_box_m` 与腰部推荐侧抓Z带 `side_grasp_z_band_m`（`point_base_m` 已按腰部中心修正），再用 `x2_ik_run_grasp(stage='pre_grasp', point_base=..., arm=...)` 一步到位至物体前沿正前方。\n\
             - 阶段3（最后 8~12 cm 由你主导质心包络）：OmniPicker TCP 位于两指指腹中心（有效指深~7cm，最大开口~10cm）。请直接对照上述 3D 空间体检单（区分实测 `visible_3d_bounds_m` 与背面推断 `inferred_3d_box_m`）、`TCP_Z vs 推荐侧抓Z带` 以及俯视/腕部真实黑色双指画面，由你自主定夺最终 `delta_base`，调 `x2_arm_reach_pose` 一步包过物体最宽处后再 `close_lift`（可按需用 `x2_wrist_measure_gap` 查 D405 表面直距，若未标定勿盲从其世界投影坐标）。\n\
             {}{locate_note}{observer_note}",
            fmt_tcp(left_tcp),
            fmt_tcp(right_tcp),
            cam_notes.join("；")
        );
        let meta = json!({
            "cameras": labels,
            "runtime_state": runtime_state,
            "head_q_rad": [head_yaw, head_pitch],
            "active_arm": eff_active_arm,
            "observer_arm": observer_arm,
            "left_tcp_base_m": left_tcp,
            "right_tcp_base_m": right_tcp,
            "tcp_to_target_delta_m": tcp_to_target.map(|(d, _)| d),
            "tcp_to_target_dist_m": tcp_to_target.map(|(_, dist)| dist),
            "stage_hint": stage_routing_hint,
            "lidar_nearest_m": lidar_nearest_val,
            "floor_nearest_m": floor_nearest_val,
            "coord_grid": vc.coord_grid_overlay,
        });
        let keep = vc.history_window_frames.clamp(1, 6);
        self.memory
            .append_visual_observation(caption, meta, frames.clone(), keep)
            .await;

        labels
    }
}

/// Detect whether a user instruction is a grasping/picking/manipulation request that should
/// start from the waist-level retracted-elbow horizontal neutral pose (`READY_PICK_ARM_POSE`).
#[allow(dead_code)]
fn is_grasp_task_intent(text: &str) -> bool {
    let t = text.trim().to_lowercase();
    if t.is_empty() {
        return false;
    }
    let has_grasp = ["抓", "拿", "夹", "取", "捡", "递", "grasp", "pick", "grab"]
        .iter()
        .any(|kw| t.contains(kw));
    if !has_grasp {
        return false;
    }
    // Exclude stop/cancel phrases even if they mention "停止抓取"
    for stop_kw in ["停止", "停下", "急停", "取消", "别抓", "不要抓", "stop", "cancel", "abort"] {
        if t.contains(stop_kw) {
            return false;
        }
    }
    true
}

/// Read persisted TCP Z offset (meters, negative along wrist_roll_link -Z) from calibration YAML if present.
fn load_persisted_tcp_z_m(side: &str) -> f64 {
    let default_z = -0.18;
    let cal_path = std::env::var("X2_CALIBRATION_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| std::path::PathBuf::from("/home/agi/embodied_edge/config/calibration"))
        .join("head_cameras_extrinsics.yaml");
    let Ok(raw) = std::fs::read_to_string(cal_path) else {
        return default_z;
    };
    let mut in_tcps = false;
    let mut in_side = false;
    let mut seq_idx = 0usize;
    let side_hdr = format!("{side}:");
    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let indent = line.len() - line.trim_start().len();
        if indent == 0 {
            in_tcps = trimmed == "tcp_offsets_m:";
            in_side = false;
            continue;
        }
        if !in_tcps {
            continue;
        }
        if trimmed == side_hdr {
            in_side = true;
            seq_idx = 0;
            continue;
        }
        if in_side {
            if let Some(rest) = trimmed.strip_prefix("- ") {
                if seq_idx == 2 {
                    if let Ok(z) = rest.trim().parse::<f64>() {
                        if z.is_finite() && (-0.28..=-0.05).contains(&z) {
                            return z;
                        }
                    }
                    return default_z;
                }
                seq_idx += 1;
            } else if trimmed.ends_with(':') {
                in_side = false;
            }
        }
    }
    default_z
}

/// Exact URDF forward kinematics for Lingxi X2 Ultra (`resources/robots/x2/urdf/x2_ultra.urdf`),
/// computing `{left,right}_gripper_tcp` position in `base_link` including the 3-DOF waist chain.
pub fn compute_x2_tcp_base_m(joints: &BTreeMap<String, f64>, side: &str) -> Option<[f64; 3]> {
    compute_x2_tcp_base_m_with_offset(joints, side, -0.14)
}

/// Exact URDF forward kinematics for `{left,right}_wrist_roll_link` in `base_link`.
pub fn compute_x2_wrist_pose_base(
    joints: &BTreeMap<String, f64>,
    side: &str,
) -> Option<([[f64; 3]; 3], [f64; 3])> {
    struct RevoluteLink {
        joint: &'static str,
        xyz: [f64; 3],
        rpy: [f64; 3],
        axis: [f64; 3],
    }

    const WAIST_CHAIN: [RevoluteLink; 3] = [
        RevoluteLink {
            joint: "waist_yaw_joint",
            xyz: [0.0, 0.0, 0.0670600000000297],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "waist_pitch_joint",
            xyz: [0.0, 0.0, 0.0880106468356499],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "waist_roll_joint",
            xyz: [0.0, 0.0, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
    ];

    const LEFT_ARM_CHAIN: [RevoluteLink; 7] = [
        RevoluteLink {
            joint: "left_shoulder_pitch_joint",
            xyz: [0.00329906676354264, 0.143031506663431, 0.241647721005027],
            rpy: [0.209439453777995, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "left_shoulder_roll_joint",
            xyz: [-0.000499991072907324, 0.0495, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
        RevoluteLink {
            joint: "left_shoulder_yaw_joint",
            xyz: [0.00122423638490546, 0.0, -0.121194848262102],
            rpy: [0.0, -0.00597565694965793, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "left_elbow_joint",
            xyz: [0.0140000000488655, 0.000199986464082369, -0.0829500000002385],
            rpy: [0.0, 0.00597565694965793, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "left_wrist_yaw_joint",
            xyz: [-0.0132797235062217, -9.75487744990788e-5, -0.120575783591803],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "left_wrist_pitch_joint",
            xyz: [0.000490001227040848, 0.0, -0.0819985359552045],
            rpy: [0.0, -0.00597566028430406, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "left_wrist_roll_joint",
            xyz: [0.0, 0.0, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
    ];

    const RIGHT_ARM_CHAIN: [RevoluteLink; 7] = [
        RevoluteLink {
            joint: "right_shoulder_pitch_joint",
            xyz: [0.00330093831251838, -0.143030971450747, 0.241648201390685],
            rpy: [-0.209442812383636, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "right_shoulder_roll_joint",
            xyz: [-0.000499999994070091, -0.0495000000000002, 0.0],
            rpy: [0.0, 0.000154003092926045, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
        RevoluteLink {
            joint: "right_shoulder_yaw_joint",
            xyz: [0.000499999999999765, 0.0, -0.121199999999934],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "right_elbow_joint",
            xyz: [0.0139999999999662, -0.0002000000000143, -0.0829500000000745],
            rpy: [0.0, 0.0, 0.0],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "right_wrist_yaw_joint",
            xyz: [-0.0140000017961392, 9.7526096753231e-5, -0.120694276209686],
            rpy: [0.0, 0.0, 3.27341906322599e-5],
            axis: [0.0, 0.0, 1.0],
        },
        RevoluteLink {
            joint: "right_wrist_pitch_joint",
            xyz: [0.0, 0.0, -0.081799999999999],
            rpy: [0.0, 0.0, -3.27341932546355e-5],
            axis: [0.0, 1.0, 0.0],
        },
        RevoluteLink {
            joint: "right_wrist_roll_joint",
            xyz: [0.0, 0.0, 0.0],
            rpy: [0.0, 0.0, 0.0],
            axis: [1.0, 0.0, 0.0],
        },
    ];

    let arm_chain: &[RevoluteLink] = match side {
        "left" => &LEFT_ARM_CHAIN,
        "right" => &RIGHT_ARM_CHAIN,
        _ => return None,
    };

    // Require at least the arm's primary shoulder & elbow feedback to exist in telemetry.
    if !joints.contains_key(arm_chain[0].joint) || !joints.contains_key(arm_chain[3].joint) {
        return None;
    }

    fn mat3_mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
        let mut c = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        c
    }

    fn mat3_vec(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    }

    fn rpy_to_mat3(rpy: [f64; 3]) -> [[f64; 3]; 3] {
        let (sr, cr) = rpy[0].sin_cos();
        let (sp, cp) = rpy[1].sin_cos();
        let (sy, cy) = rpy[2].sin_cos();
        let rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]];
        let ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]];
        let rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]];
        mat3_mul(mat3_mul(rz, ry), rx)
    }

    fn axis_angle_to_mat3(axis: [f64; 3], angle: f64) -> [[f64; 3]; 3] {
        let norm = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        if norm < 1e-12 || angle.abs() < 1e-15 {
            return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        }
        let (x, y, z) = (axis[0] / norm, axis[1] / norm, axis[2] / norm);
        let (s, c) = angle.sin_cos();
        let omc = 1.0 - c;
        [
            [c + x * x * omc, x * y * omc - z * s, x * z * omc + y * s],
            [y * x * omc + z * s, c + y * y * omc, y * z * omc - x * s],
            [z * x * omc - y * s, z * y * omc + x * s, c + z * z * omc],
        ]
    }

    let mut rot = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let mut pos = [0.0; 3];

    for link in WAIST_CHAIN.iter().chain(arm_chain.iter()) {
        let dp = mat3_vec(rot, link.xyz);
        pos = [pos[0] + dp[0], pos[1] + dp[1], pos[2] + dp[2]];
        rot = mat3_mul(rot, rpy_to_mat3(link.rpy));
        let q = joints.get(link.joint).copied().unwrap_or(0.0);
        rot = mat3_mul(rot, axis_angle_to_mat3(link.axis, q));
    }

    Some((rot, pos))
}

pub fn compute_x2_tcp_base_m_with_offset(
    joints: &BTreeMap<String, f64>,
    side: &str,
    tcp_z_m: f64,
) -> Option<[f64; 3]> {
    let (rot, pos) = compute_x2_wrist_pose_base(joints, side)?;
    // OmniPicker TCP offset [0.0, 0.0, tcp_z_m] in {left,right}_wrist_roll_link
    let tcp_dp = [
        rot[0][2] * tcp_z_m,
        rot[1][2] * tcp_z_m,
        rot[2][2] * tcp_z_m,
    ];
    Some([pos[0] + tcp_dp[0], pos[1] + tcp_dp[1], pos[2] + tcp_dp[2]])
}

struct ObserverOverlayData {
    axes_param: String,
    tcp_param: Option<String>,
    axis_summary_cn: String,
}

fn load_wrist_d405_extrinsics(side: &str) -> ([f64; 3], [f64; 3], f64) {
    let mut t = [0.045, 0.0, -0.055];
    let mut rpy = [std::f64::consts::PI, 0.0, -std::f64::consts::FRAC_PI_2];
    let mut fov_h = 84.0;
    let cal_path = std::env::var("X2_CALIBRATION_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| std::path::PathBuf::from("/home/agi/embodied_edge/config/calibration"))
        .join("wrist_d405_extrinsics.yaml");
    let Ok(raw) = std::fs::read_to_string(cal_path) else {
        return (t, rpy, fov_h);
    };
    let mut in_side = false;
    let mut field = "";
    let mut seq = 0usize;
    let hdr = format!("{side}:");
    for line in raw.lines() {
        let tr = line.trim();
        if tr.is_empty() || tr.starts_with('#') {
            continue;
        }
        let indent = line.len() - line.trim_start().len();
        if indent == 0 {
            in_side = tr == hdr;
            field = "";
            continue;
        }
        if !in_side {
            continue;
        }
        if tr.starts_with("translation_m:") {
            field = "t";
            seq = 0;
            if let Some(inline) = tr.strip_prefix("translation_m:").map(str::trim) {
                if inline.starts_with('[') && inline.ends_with(']') {
                    let nums: Vec<f64> = inline[1..inline.len() - 1]
                        .split(',')
                        .filter_map(|s| s.trim().parse().ok())
                        .collect();
                    if nums.len() == 3 {
                        t = [nums[0], nums[1], nums[2]];
                    }
                }
            }
        } else if tr.starts_with("rpy_rad:") {
            field = "r";
            seq = 0;
            if let Some(inline) = tr.strip_prefix("rpy_rad:").map(str::trim) {
                if inline.starts_with('[') && inline.ends_with(']') {
                    let nums: Vec<f64> = inline[1..inline.len() - 1]
                        .split(',')
                        .filter_map(|s| s.trim().parse().ok())
                        .collect();
                    if nums.len() == 3 {
                        rpy = [nums[0], nums[1], nums[2]];
                    }
                }
            }
        } else if let Some(rest) = tr.strip_prefix("fov_deg_h:") {
            if let Ok(v) = rest.trim().parse::<f64>() {
                if (40.0..=130.0).contains(&v) {
                    fov_h = v;
                }
            }
            field = "";
        } else if let Some(rest) = tr.strip_prefix("- ") {
            if let Ok(v) = rest.trim().parse::<f64>() {
                if field == "t" && seq < 3 {
                    t[seq] = v;
                } else if field == "r" && seq < 3 {
                    rpy[seq] = v;
                }
                seq += 1;
            }
        } else if tr.ends_with(':') {
            field = "";
        }
    }
    (t, rpy, fov_h)
}

fn compute_x2_observer_overlay(
    joints: &BTreeMap<String, f64>,
    observer_arm: &str,
    active_tcp_base: Option<[f64; 3]>,
) -> Option<ObserverOverlayData> {
    let (r_bw, p_bw) = compute_x2_wrist_pose_base(joints, observer_arm)?;
    let (t_wc, rpy_wc, fov_h) = load_wrist_d405_extrinsics(observer_arm);
    let (sr, cr) = rpy_wc[0].sin_cos();
    let (sp, cp) = rpy_wc[1].sin_cos();
    let (sy, cy) = rpy_wc[2].sin_cos();
    let rx = [[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]];
    let ry = [[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]];
    let rz = [[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]];
    let mul3 = |a: [[f64; 3]; 3], b: [[f64; 3]; 3]| -> [[f64; 3]; 3] {
        let mut c = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            }
        }
        c
    };
    let mv = |m: [[f64; 3]; 3], v: [f64; 3]| -> [f64; 3] {
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    };
    let r_wc = mul3(mul3(rz, ry), rx);
    let r_bc = mul3(r_bw, r_wc);
    let dt = mv(r_bw, t_wc);
    let p_bc = [p_bw[0] + dt[0], p_bw[1] + dt[1], p_bw[2] + dt[2]];

    // R_cb = R_bc^T maps base_link vectors into observer camera optical frame (+x right, +y down, +z depth)
    let r_cb = [
        [r_bc[0][0], r_bc[1][0], r_bc[2][0]],
        [r_bc[0][1], r_bc[1][1], r_bc[2][1]],
        [r_bc[0][2], r_bc[1][2], r_bc[2][2]],
    ];

    // Compass in bottom-right corner (norm1000: ox=865, oy=825); project base +X, +Y, +Z onto image plane
    let (ox, oy) = (865.0_f64, 825.0_f64);
    let aspect = 480.0 / 270.0;
    let arm_len_u = 82.0_f64;
    let arm_len_v = arm_len_u * aspect;
    let proj_axis = |v_base: [f64; 3]| -> (f64, f64) {
        let vc = mv(r_cb, v_base);
        (
            (ox + vc[0] * arm_len_u).clamp(20.0, 980.0),
            (oy + vc[1] * arm_len_v).clamp(20.0, 980.0),
        )
    };
    let (xx, xy) = proj_axis([1.0, 0.0, 0.0]);
    let (yx, yy) = proj_axis([0.0, 1.0, 0.0]);
    let (zx, zy) = proj_axis([0.0, 0.0, 1.0]);
    let axes_param = format!("{ox:.1},{oy:.1},{xx:.1},{xy:.1},{yx:.1},{yy:.1},{zx:.1},{zy:.1}");

    // Project active arm TCP into observer wrist image (480x270, 84 deg HFOV)
    let tcp_param = active_tcp_base.and_then(|pt| {
        let dp = [pt[0] - p_bc[0], pt[1] - p_bc[1], pt[2] - p_bc[2]];
        let pc = mv(r_cb, dp);
        if pc[2] <= 0.05 {
            return None;
        }
        let fx_norm = 500.0 / (fov_h.to_radians() / 2.0).tan();
        let fy_norm = fx_norm * aspect;
        let u_n = 500.0 + fx_norm * (pc[0] / pc[2]);
        let v_n = 500.0 + fy_norm * (pc[1] / pc[2]);
        if (0.0..=1000.0).contains(&u_n) && (0.0..=1000.0).contains(&v_n) {
            Some(format!("{u_n:.1},{v_n:.1}"))
        } else {
            None
        }
    });

    // Human-readable image-to-base_link axis summary
    let fmt_vec = |v: [f64; 3]| -> String {
        let labels = [("+X前", "-X后"), ("+Y左", "-Y右"), ("+Z上", "-Z下")];
        let mut comps: Vec<(f64, &str, f64)> = (0..3)
            .map(|i| (v[i].abs(), if v[i] >= 0.0 { labels[i].0 } else { labels[i].1 }, v[i]))
            .collect();
        comps.sort_by(|a, b| b.0.total_cmp(&a.0));
        let parts: Vec<String> = comps
            .iter()
            .filter(|(m, _, _)| *m >= 0.25)
            .take(2)
            .map(|(_, l, val)| format!("{l}({val:+.2})"))
            .collect();
        if parts.is_empty() {
            format!("{}({:+.2})", comps[0].1, comps[0].2)
        } else {
            parts.join("+")
        }
    };
    let v_right = [r_bc[0][0], r_bc[1][0], r_bc[2][0]];
    let v_up = [-r_bc[0][1], -r_bc[1][1], -r_bc[2][1]];
    let v_depth = [r_bc[0][2], r_bc[1][2], r_bc[2][2]];
    let axis_summary_cn = format!(
        "画面向右≈{}；画面向上≈{}；画面变深(远离副手)≈{}",
        fmt_vec(v_right),
        fmt_vec(v_up),
        fmt_vec(v_depth)
    );

    Some(ObserverOverlayData {
        axes_param,
        tcp_param,
        axis_summary_cn,
    })
}

#[cfg(test)]
mod tests {
    use super::compute_x2_tcp_base_m;
    use std::collections::BTreeMap;

    #[test]
    fn x2_tcp_fk_matches_urdf_zero_and_nonzero_poses() {
        let mut q = BTreeMap::new();
        for name in [
            "waist_yaw_joint",
            "waist_pitch_joint",
            "waist_roll_joint",
            "left_shoulder_pitch_joint",
            "left_shoulder_roll_joint",
            "left_shoulder_yaw_joint",
            "left_elbow_joint",
            "left_wrist_yaw_joint",
            "left_wrist_pitch_joint",
            "left_wrist_roll_joint",
            "right_shoulder_pitch_joint",
            "right_shoulder_roll_joint",
            "right_shoulder_yaw_joint",
            "right_elbow_joint",
            "right_wrist_yaw_joint",
            "right_wrist_pitch_joint",
            "right_wrist_roll_joint",
        ] {
            q.insert(name.to_string(), 0.0);
        }
        let l0 = compute_x2_tcp_base_m(&q, "left").expect("left tcp");
        let r0 = compute_x2_tcp_base_m(&q, "right").expect("right tcp");
        // Exact match against x2_ultra.urdf zero-pose FK (< 1e-6 m)
        let exp_l0 = [0.006565605141515722, 0.30520106782135814, -0.12765503273059514];
        let exp_r0 = [0.0032167516074119965, -0.30520499429110265, -0.12766653824376928];
        for i in 0..3 {
            assert!((l0[i] - exp_l0[i]).abs() < 1e-6, "l0[{i}]: {l0:?} vs {exp_l0:?}");
            assert!((r0[i] - exp_r0[i]).abs() < 1e-6, "r0[{i}]: {r0:?} vs {exp_r0:?}");
        }

        // Exact match against x2_ultra.urdf with non-zero 3-DOF waist + 7-DOF right arm
        q.insert("waist_yaw_joint".into(), 0.12);
        q.insert("waist_pitch_joint".into(), 0.08);
        q.insert("waist_roll_joint".into(), -0.05);
        q.insert("right_shoulder_pitch_joint".into(), -0.6);
        q.insert("right_shoulder_roll_joint".into(), -0.2);
        q.insert("right_shoulder_yaw_joint".into(), 0.15);
        q.insert("right_elbow_joint".into(), -1.2);
        q.insert("right_wrist_yaw_joint".into(), 0.3);
        q.insert("right_wrist_pitch_joint".into(), -0.25);
        q.insert("right_wrist_roll_joint".into(), 0.1);
        let r1 = compute_x2_tcp_base_m(&q, "right").expect("right raised");
        let exp_r1 = [0.4864905324406181, -0.13280807368832592, 0.29914635071704476];
        for i in 0..3 {
            assert!((r1[i] - exp_r1[i]).abs() < 1e-6, "r1[{i}]: {r1:?} vs {exp_r1:?}");
        }
    }
}
