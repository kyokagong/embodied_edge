//! Upright recovery and neutral reference geometry. Joint/IMU matching does
//! not identify foot contact, seat support, or a measured pelvis height.
use super::reference::RecoveryWindow;
use crate::blinkmorph_features::{motion_goal, MotionFrame, RobotProfile};
use edge_core::execution_wire::Observation;
use serde::{Deserialize, Serialize};

const PERIOD: f32 = 0.02;
const MAX_SETTLING_TICKS: usize = 150;
const NEUTRAL_DWELL: usize = 50;
/// Maximum consecutive ticks where `sequence` advances while the conservative
/// `min(joint, imu)` timestamp stays pinned to an unchanged IMU frame.
const MAX_CONSECUTIVE_TIED_TIMESTAMPS: u32 = 5;

#[derive(Clone, Copy, Debug)]
pub enum EntryKind {
    HalfSquat,
    Neutral,
    SupervisedNeutral,
    HoistedPreparation,
}
impl EntryKind {
    pub(super) fn task_id(self) -> &'static str {
        match self {
            Self::HalfSquat => "standing_half_squat",
            Self::Neutral | Self::SupervisedNeutral | Self::HoistedPreparation => "standing_neutral",
        }
    }
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StandingStatus {
    pub available: bool,
    pub stage: String,
    /// Absolute source frame, never an index into the complete clip from zero.
    pub reference_frame: Option<usize>,
    /// Compatibility field. Holding a reference does not certify a physical pose.
    pub measured_neutral: bool,
    pub reason: Option<String>,
}
impl Default for StandingStatus {
    fn default() -> Self {
        Self {
            available: false,
            stage: "unavailable".into(),
            reference_frame: None,
            measured_neutral: false,
            reason: None,
        }
    }
}
pub struct StandingPlan {
    window: RecoveryWindow,
    seated: Option<RecoveryWindow>,
}

#[derive(Clone, Copy)]
struct RecoveryMatch<'a> {
    window: &'a RecoveryWindow,
    frame: usize,
    seated: bool,
    error: f32,
    gravity_dot: f32,
}
enum Phase {
    Recovery {
        index: usize,
    },
    Settling {
        frame: MotionFrame,
        ticks: usize,
    },
    Returning {
        start: [f32; 22],
        heading: [f32; 4],
        ticks: usize,
        duration: usize,
    },
    Holding {
        heading: [f32; 4],
    },
    Fault,
}
pub struct StandingTask {
    source_clip: String,
    source_case: String,
    frames: Vec<MotionFrame>,
    feedback_previous: Option<MotionFrame>,
    source_first: usize,
    reference_height: f32,
    hold_reference: MotionFrame,
    runtime_session: String,
    phase: Phase,
    status: StandingStatus,
    prepared: Option<(Observation, [f32; 670])>,
    entry_sequence: u64,
    entry_observed_ns: u64,
    last_sequence: u64,
    last_observed_ns: u64,
    consecutive_tied_timestamps: u32,
    dwell: usize,
    supervised: bool,
    hoisted: bool,
    natural_standing: bool,
    supervised_origin: Option<[f32; 22]>,
}
fn reference_native(profile: &RobotProfile, frame: &MotionFrame) -> [f32; 22] {
    let mut native = [0.; 22];
    for (canonical, &index) in profile.perm.iter().enumerate() {
        if index >= 0 {
            native[index as usize] =
                (frame.q[canonical] - profile.offset[canonical]) / profile.sign[canonical];
        }
    }
    native
}
fn recovery_joint_tolerance(native_index: i32, seated: bool) -> f32 {
    match native_index {
        // A normal seated pose can have less hip flexion and flatter feet
        // than the recorded sit-to-stand. Keep sideways and twist limits.
        0 | 3 | 4 | 6 | 9 | 10 if seated => 0.70,
        ..=11 => 0.35,
        12..=13 => 0.5,
        _ => 2.0,
    }
}

fn recovery_mismatch(
    profile: &RobotProfile,
    observation: &Observation,
    candidate: RecoveryMatch<'_>,
    gravity_limit: f32,
    supported_entry: bool,
) -> String {
    let target = reference_native(profile, &candidate.window.clip.frames[candidate.frame]);
    let check_joints = candidate.seated || !supported_entry;
    let mut joints: Vec<_> = (0..target.len())
        .filter_map(|index| {
            let actual = observation.q[index];
            let reference = target[index];
            let difference = (actual - reference).abs();
            let limit = recovery_joint_tolerance(index as i32, candidate.seated);
            (check_joints && difference > limit).then_some((
                difference / limit,
                serde_json::json!({"name":profile.native_joint_names[index], "actual_rad":actual,
                    "reference_rad":reference, "difference_rad":difference, "limit_rad":limit}),
            ))
        })
        .collect();
    joints.sort_by(|a, b| b.0.total_cmp(&a.0));
    let joint_count = joints.len();
    let details = serde_json::json!({
        "frame": candidate.frame,
        "reference_kind": if candidate.seated { "seated" } else { "half_squat" },
        "joints": joints.into_iter().take(3).map(|(_, joint)| joint).collect::<Vec<_>>(),
        "joint_count": joint_count,
        "gravity_angle_deg": candidate.gravity_dot.clamp(-1., 1.).acos().to_degrees(),
        "gravity_limit_deg": gravity_limit.acos().to_degrees(),
        "gravity_matches": candidate.gravity_dot >= gravity_limit,
    });
    format!("standing_pose_outside_half_squat_window:{details}")
}

impl StandingPlan {
    pub fn new(profile: &RobotProfile, window: RecoveryWindow) -> Result<Self, String> {
        Self::with_seated(profile, window, None)
    }

    pub fn with_seated(
        profile: &RobotProfile,
        window: RecoveryWindow,
        seated: Option<RecoveryWindow>,
    ) -> Result<Self, String> {
        profile.anchor_pose([0.; 3], [1., 0., 0., 0.], &profile.default_joint_pos)?;
        for window in std::iter::once(&window).chain(seated.as_ref()) {
            Self::validate_window(profile, window)?;
        }
        Ok(Self { window, seated })
    }

    fn validate_window(profile: &RobotProfile, window: &RecoveryWindow) -> Result<(), String> {
        if profile.native_joint_names.len() != 22
            || profile.imu_body != "pelvis"
            || profile.anchor_body != "torso_link"
            || window.case_id.is_empty()
            || window.start_frame >= window.stand_frame
            || window.stand_frame > window.hold_end_frame
            || window.clip.frames.len() <= window.hold_end_frame
        {
            return Err("standing_half_squat_window_required".into());
        }
        for frame in &window.clip.frames[window.start_frame..=window.hold_end_frame] {
            if !frame
                .q
                .iter()
                .chain(frame.qd.iter())
                .chain(frame.pelvis_position.iter())
                .chain(frame.anchor_position.iter())
                .all(|x| x.is_finite())
                || frame.pelvis_position[2] <= 0.
            {
                return Err("standing_reference_invalid".into());
            }
            heading(frame.pelvis_quaternion)?;
            heading(frame.anchor_quaternion)?;
        }
        Ok(())
    }

    fn match_recovery<'a>(
        &'a self,
        profile: &RobotProfile,
        obs: &Observation,
        canonical: [f32; 29],
        supported_entry: bool,
    ) -> Result<RecoveryMatch<'a>, String> {
        let gravity = up_axis(obs.pelvis_quaternion);
        let gravity_limit = if supported_entry { 0.90 } else { 0.98 };
        let mut best: Option<RecoveryMatch<'_>> = None;
        let mut closest_with_valid_gravity: Option<RecoveryMatch<'_>> = None;
        let mut closest_gravity: Option<RecoveryMatch<'_>> = None;
        let windows = std::iter::once((&self.window, false))
            .chain(self.seated.as_ref().map(|window| (window, true)));
        for (window, seated) in windows {
            for frame in window.start_frame..=window.stand_frame {
                let reference = &window.clip.frames[frame];
                let error = canonical.iter().zip(reference.q).enumerate()
                    .map(|(c, (actual, target))| {
                        (actual - target).abs() / recovery_joint_tolerance(profile.perm[c], seated)
                    })
                    .fold(0., f32::max);
                let gravity_dot = gravity.iter().zip(up_axis(reference.pelvis_quaternion))
                    .map(|(a, b)| a * b).sum::<f32>();
                let candidate = RecoveryMatch { window, frame, seated, error, gravity_dot };
                if closest_gravity.is_none_or(|previous| gravity_dot > previous.gravity_dot) {
                    closest_gravity = Some(candidate);
                }
                if gravity_dot < gravity_limit {
                    continue;
                }
                if closest_with_valid_gravity.is_none_or(|previous| error < previous.error) {
                    closest_with_valid_gravity = Some(candidate);
                }
                // Preserve the original hoisted half-squat path. The added
                // seated path requires a match even in that profile.
                if (error <= 1. || (supported_entry && !seated))
                    && best.is_none_or(|previous| error < previous.error)
                {
                    best = Some(candidate);
                }
            }
        }
        best.ok_or_else(|| {
            closest_with_valid_gravity.or(closest_gravity).map_or_else(
                || "standing_pose_outside_half_squat_window".into(),
                |candidate| recovery_mismatch(profile, obs, candidate, gravity_limit, supported_entry),
            )
        })
    }

    pub fn enter(
        &self,
        profile: &RobotProfile,
        obs: &Observation,
        kind: EntryKind,
    ) -> Result<StandingTask, String> {
        self.enter_checked(profile, obs, kind, false)
    }
    pub(super) fn neutral_height(&self) -> f32 {
        self.window.clip.frames[self.window.hold_end_frame].pelvis_position[2]
    }
    pub(super) fn held_pose_goal(
        &self,
        profile: &RobotProfile,
        obs: &Observation,
        target: &[f32; 22],
        anchor: [f32; 4],
    ) -> Result<[f32; 670], String> {
        let height = self.window.clip.frames[self.window.hold_end_frame].pelvis_position[2];
        let frame = geometry(profile, target, [0.; 22], heading(obs.pelvis_quaternion)?, height)?;
        motion_goal(std::slice::from_ref(&frame), 0, anchor)
    }
    /// In the authorized hoisted mode, reference distance selects the closest
    /// training frame rather than granting hardware authority. The independent
    /// SDK still checks actual joint limits, tracking, effort, freshness and tilt.
    pub fn enter_hoisted(
        &self,
        profile: &RobotProfile,
        obs: &Observation,
        kind: EntryKind,
    ) -> Result<StandingTask, String> {
        self.enter_checked(profile, obs, kind, true)
    }
    fn enter_checked(
        &self,
        profile: &RobotProfile,
        obs: &Observation,
        kind: EntryKind,
        supported_entry: bool,
    ) -> Result<StandingTask, String> {
        validate_observation(obs)?;
        let hoisted = matches!(kind, EntryKind::HoistedPreparation);
        let supervised = matches!(kind, EntryKind::SupervisedNeutral) | hoisted;
        if supervised && !hoisted {
            if let Some((joint, (actual, target))) = obs
                .q
                .iter()
                .zip(&profile.default_joint_pos)
                .enumerate()
                .find(|(_, (q, default))| (*q - *default).abs() > 0.20)
            {
                return Err(format!(
                    "supervised_neutral_entry_joint_{joint}_error_rad:{:.6}_exceeds_0.20",
                    (actual - target).abs()
                ));
            }
        }
        let recovery = match kind {
            EntryKind::HalfSquat if !standing_envelope(profile, obs) => {
                let canonical = profile.canonical(&obs.q, false)?;
                Some(self.match_recovery(profile, obs, canonical, supported_entry)?)
            }
            EntryKind::SupervisedNeutral if !standing_envelope(profile, obs) => {
                return Err("standing_pose_outside_neutral_entry_envelope".into());
            }
            _ => None,
        };
        let window = recovery.map_or(&self.window, |candidate| candidate.window);
        let first = recovery.map(|candidate| candidate.frame);
        if matches!(kind, EntryKind::HalfSquat | EntryKind::SupervisedNeutral)
            && upright(obs) < 0.70
        {
            return Err("standing_upright_pose_required".into());
        }
        let reference_height =
            window.clip.frames[window.hold_end_frame].pelvis_position[2];
        let mut task = StandingTask {
            source_clip: window.clip.name.clone(),
            source_case: window.case_id.clone(),
            frames: vec![],
            feedback_previous: None,
            source_first: first.unwrap_or(window.hold_end_frame),
            reference_height,
            hold_reference:window.clip.frames[window.hold_end_frame].clone(),
            runtime_session: obs.runtime_session.clone(),
            phase: Phase::Fault,
            status: StandingStatus {
                available: true,
                stage: "settling".into(),
                reference_frame: None,
                measured_neutral: false,
                reason: None,
            },
            prepared: None,
            entry_sequence: obs.sequence,
            entry_observed_ns: obs.observed_at_ns,
            last_sequence: 0,
            last_observed_ns: 0,
            consecutive_tied_timestamps: 0,
            dwell: 0,
            supervised,
            hoisted,
            natural_standing: window.stand_frame == window.hold_end_frame,
            supervised_origin: None,
        };
        if let Some(first) = first {
            let alignment = mul(
                heading(obs.pelvis_quaternion)?,
                inv(heading(window.clip.frames[first].pelvis_quaternion)?),
            );
            let mut previous=window.clip.frames[first.saturating_sub(1)].clone();
            previous.pelvis_position=rotate(alignment,previous.pelvis_position);
            previous.anchor_position=rotate(alignment,previous.anchor_position);
            previous.pelvis_quaternion=mul(alignment,previous.pelvis_quaternion);
            previous.anchor_quaternion=mul(alignment,previous.anchor_quaternion);
            task.feedback_previous=Some(previous);
            task.frames = window.clip.frames[first..=window.hold_end_frame]
                .iter()
                .cloned()
                .map(|mut frame| {
                    frame.pelvis_position = rotate(alignment, frame.pelvis_position);
                    frame.anchor_position = rotate(alignment, frame.anchor_position);
                    frame.pelvis_quaternion = mul(alignment, frame.pelvis_quaternion);
                    frame.anchor_quaternion = mul(alignment, frame.anchor_quaternion);
                    frame
                })
                .collect();
            task.phase = Phase::Recovery { index: 0 };
            task.status.stage = "recovery".into();
            task.status.reference_frame = Some(first);
        } else if !supervised {
            task.phase=Phase::Holding {heading:heading(obs.pelvis_quaternion)?};
            task.status.stage="holding".into();
        } else {
            task.phase = Phase::Settling {frame:geometry(profile,&obs.q,[0.;22],heading(obs.pelvis_quaternion)?,reference_height)?,ticks:0};
        }
        if !supervised {
            if let Some(last)=task.frames.last(){task.hold_reference=last.clone();}
            else {
                let alignment=mul(heading(obs.pelvis_quaternion)?,inv(heading(task.hold_reference.pelvis_quaternion)?));
                task.hold_reference.pelvis_position=rotate(alignment,task.hold_reference.pelvis_position);
                task.hold_reference.anchor_position=rotate(alignment,task.hold_reference.anchor_position);
                task.hold_reference.pelvis_quaternion=mul(alignment,task.hold_reference.pelvis_quaternion);
                task.hold_reference.anchor_quaternion=mul(alignment,task.hold_reference.anchor_quaternion);
            }
            task.hold_reference.qd=[0.;29];
        }
        Ok(task)
    }
}
impl StandingTask {
    pub(super) fn command_source_frame(&self) -> Option<usize> {
        match self.phase {
            Phase::Recovery { index } => Some(self.source_first+index),
            Phase::Holding { .. } if !self.supervised => Some(self.source_first+self.frames.len().saturating_sub(1)),
            _ => None,
        }
    }
    /// Absolute source indices for diagnosis only; never advances the reference.
    pub(super) fn reference_provenance(&self) -> serde_json::Value {
        let last = self.source_first + self.frames.len().saturating_sub(1);
        let (command, feedback) = match self.phase {
            Phase::Recovery { index } => {
                let command = self.source_first + index;
                let current = command.saturating_sub(1);
                (Some(command), Some(std::array::from_fn::<_,4,_>(|k| (current+k).min(last))))
            }
            Phase::Holding { .. } if !self.supervised => (Some(last), Some([last;4])),
            _ => (None, None),
        };
        serde_json::json!({"clip":self.source_clip,"case":self.source_case,"command_frame":command,
            "feedback_frames":feedback,"stage":self.status.stage})
    }
    pub(super) fn feedback_window(&self)->([MotionFrame;4],usize) {
        match self.phase {
            Phase::Recovery{index} => {
                recovery_feedback_window(&self.frames,self.feedback_previous.as_ref(),self.source_first,index)
            }
            _ => (std::array::from_fn(|_|self.hold_reference.clone()),3),
        }
    }

    fn fail<T>(&mut self, reason: impl Into<String>) -> Result<T, String> {
        let reason = reason.into();
        self.phase = Phase::Fault;
        self.prepared = None;
        self.dwell = 0;
        self.status.stage = "fault".into();
        self.status.measured_neutral = false;
        self.status.reason = Some(reason.clone());
        Err(reason)
    }
    /// Returns true when a newer joint sequence arrived while the aggregate
    /// `min(joint, imu)` timestamp remained pinned to the previous frame.
    pub(super) fn observation_timestamp_tied(&self, obs: &Observation) -> bool {
        self.last_sequence != 0
            && obs.sequence > self.last_sequence
            && obs.observed_at_ns == self.last_observed_ns
    }

    fn validate(&self, obs: &Observation) -> Result<(), String> {
        validate_observation(obs)?;
        if obs.runtime_session != self.runtime_session {
            return Err("standing_runtime_session_changed".into());
        }
        if obs.sequence < self.entry_sequence || obs.observed_at_ns < self.entry_observed_ns {
            return Err("standing_observation_precedes_entry".into());
        }
        if obs.sequence <= self.last_sequence || obs.observed_at_ns < self.last_observed_ns {
            return Err("standing_observation_not_fresh".into());
        }
        if obs.observed_at_ns == self.last_observed_ns
            && ((self.supervised && !self.hoisted)
                || self.consecutive_tied_timestamps >= MAX_CONSECUTIVE_TIED_TIMESTAMPS)
        {
            return Err("standing_observation_not_fresh".into());
        }
        // Normal policy execution uses the runtime's per-observation freshness
        // checks. The separately scoped trial retains its observation cadence.
        if self.supervised && !self.hoisted && self.last_observed_ns != 0
            && obs.observed_at_ns - self.last_observed_ns > 80_000_000
        {
            return Err("standing_observation_gap".into());
        }
        Ok(())
    }
    /// Preparing a tensor does not advance time, reference, or measured dwell.
    pub fn goal(
        &mut self,
        profile: &RobotProfile,
        obs: &Observation,
    ) -> Result<[f32; 670], String> {
        self.goal_with_root(profile,obs,obs.pelvis_quaternion)
    }
    pub(super) fn goal_with_root(&mut self,profile:&RobotProfile,obs:&Observation,model_root:[f32;4])->Result<[f32;670],String> {
        if let Err(error) = self.validate(obs) {
            return self.fail(error);
        }
        if matches!(self.phase, Phase::Fault) {
            return Err("standing_task_retired".into());
        }
        if let Some((prepared, goal)) = &self.prepared {
            if same_observation(prepared, obs) {
                return Ok(*goal);
            }
            // A newer observation arrived before `published()` consumed the
            // prior prepared goal (e.g. during a hold/override cycle). Clear
            // the stale prepared entry and rebuild instead of faulting.
            self.prepared = None;
        }
        let built = (|| {
            let actual_anchor = profile.anchor_quaternion(model_root, &obs.q)?;
            let mut future = Vec::with_capacity(10);
            match &self.phase {
                Phase::Recovery { index } => {
                    // Beyond the selected window, pad with measured, zero-velocity
                    // settling geometry rather than the moving reference endpoint.
                    let mut settling = geometry(
                        profile,
                        &obs.q,
                        [0.; 22],
                        heading(model_root)?,
                        self.reference_height,
                    )?;
                    // motion_goal uses one first-frame origin across the whole
                    // horizon. Keep padding in the source endpoint's world XY,
                    // rather than mixing that frame with geometry around zero.
                    let endpoint = self.frames.last().ok_or("standing_reference_empty")?;
                    for axis in 0..2 {
                        settling.pelvis_position[axis] += endpoint.pelvis_position[axis];
                        settling.anchor_position[axis] += endpoint.pelvis_position[axis];
                    }
                    for k in 0..10 {
                        let padding=if self.natural_standing {&self.hold_reference}else{&settling};
                        future.push(self.frames.get(index + k).unwrap_or(padding).clone());
                    }
                }
                Phase::Settling { frame, .. } => {
                    future.resize(10, frame.clone());
                }
                Phase::Returning {
                    start,
                    heading,
                    ticks,
                    duration,
                } => {
                    for k in 0..10 {
                        let (q, qd) =
                            quintic(profile, start, (ticks + k).min(*duration), *duration);
                        future.push(geometry(profile, &q, qd, *heading, self.reference_height)?);
                    }
                }
                Phase::Holding { .. } if !self.supervised => {future.resize(10,self.hold_reference.clone());}
                Phase::Holding { heading } => {
                    let frame = geometry(
                        profile,
                        &profile.default_joint_pos,
                        [0.; 22],
                        *heading,
                        self.reference_height,
                    )?;
                    future.resize(10, frame);
                }
                Phase::Fault => return Err("standing_task_retired".into()),
            }
            motion_goal(&future, 0, actual_anchor)
        })();
        match built {
            Ok(goal) => {
                self.prepared = Some((obs.clone(), goal));
                Ok(goal)
            }
            Err(error) => self.fail(error),
        }
    }
    /// The supervised command follows the neutral reference, independently of
    /// policy residuals. Only its first publication's observation establishes
    /// the native origin. The raw policy output remains separate audit data.
    pub fn command_native(
        &mut self,
        profile: &RobotProfile,
        obs: &Observation,
        raw_native: &[f32; 22],
    ) -> Result<[f32; 22], String> {
        if let Err(error) = self.validate(obs) {
            return self.fail(error);
        }
        if !self
            .prepared
            .as_ref()
            .is_some_and(|(prepared, _)| same_observation(prepared, obs))
        {
            return self.fail("standing_command_observation_mismatch");
        }
        if raw_native.iter().any(|q| !q.is_finite()) {
            return self.fail("standing_raw_native_not_finite");
        }
        if !self.supervised {
            return Ok(*raw_native);
        }
        let Some(origin) = self.supervised_origin else {
            if let Some((joint, (actual, target))) = obs
                .q
                .iter()
                .zip(&profile.default_joint_pos)
                .enumerate()
                .find(|(_, (q, default))| !self.hoisted && (*q - *default).abs() > 0.20)
            {
                return self.fail(format!(
                    "supervised_neutral_entry_joint_{joint}_error_rad:{:.6}_exceeds_0.20",
                    (actual - target).abs()
                ));
            }
            self.supervised_origin = Some(obs.q);
            return Ok(obs.q);
        };
        match &self.phase {
            Phase::Settling { .. } => Ok(origin),
            Phase::Returning {
                start,
                ticks,
                duration,
                ..
            } => Ok(quintic(profile, start, *ticks, *duration).0),
            Phase::Holding { .. } => profile
                .default_joint_pos
                .clone()
                .try_into()
                .map_err(|_| "Q1 joint count mismatch".into()),
            _ => self.fail("supervised_neutral_command_phase_invalid"),
        }
    }
    /// Call only after an authenticated SDK publication receipt succeeds. This
    /// helper never assumes the requested reference was physically reached.
    pub fn published(&mut self, profile: &RobotProfile, obs: &Observation) -> Result<(), String> {
        if let Err(error) = self.validate(obs) {
            return self.fail(error);
        }
        if !self
            .prepared
            .as_ref()
            .is_some_and(|(prepared, _)| same_observation(prepared, obs))
        {
            return self.fail("standing_publication_observation_mismatch");
        }
        self.prepared = None;
        if obs.observed_at_ns == self.last_observed_ns {
            self.consecutive_tied_timestamps = self.consecutive_tied_timestamps.saturating_add(1);
        } else {
            self.consecutive_tied_timestamps = 0;
        }
        self.last_sequence = obs.sequence;
        self.last_observed_ns = obs.observed_at_ns;
        let result: Result<(), String> = (|| {
            match &mut self.phase {
                Phase::Recovery { index } => {
                    *index += 1;
                    if *index >= self.frames.len() {
                        self.phase=Phase::Holding {heading:heading(obs.pelvis_quaternion)?};
                        self.status.stage="holding".into();
                        self.status.reference_frame = None;
                    } else {
                        self.status.reference_frame = Some(self.source_first + *index);
                    }
                }
                Phase::Settling { ticks, .. } => {
                    *ticks += 1;
                    if *ticks > MAX_SETTLING_TICKS {
                        return Err("standing_settling_timeout".into());
                    }
                    if max_abs(&obs.qd) <= 0.3
                        && gyro_speed(obs) <= 0.3
                        && (self.hoisted || upright(obs) >= 0.95)
                    {
                        // A delayed settling observation cannot rebase an
                        // already published supervised target into a step.
                        let start = if self.supervised {
                            self.supervised_origin.unwrap_or(obs.q)
                        } else {
                            obs.q
                        };
                        let distance = start
                            .iter()
                            .zip(&profile.default_joint_pos)
                            .map(|(a, b)| (a - b).abs())
                            .fold(0., f32::max);
                        let max_velocity = if self.hoisted {
                            0.08
                        } else if self.supervised {
                            0.06
                        } else {
                            0.8
                        };
                        let duration = (if self.hoisted { 20_f32 } else { 2_f32 })
                            .max(1.875 * distance / max_velocity)
                            .max((5.773_503 * distance / 2.).sqrt());
                        if !self.hoisted && duration > 10. {
                            return Err("standing_neutral_transition_exceeds_budget".into());
                        }
                        self.phase = Phase::Returning {
                            start,
                            heading: heading(obs.pelvis_quaternion)?,
                            ticks: 0,
                            duration: (duration / PERIOD).ceil() as usize,
                        };
                        self.status.stage = "returning_neutral".into();
                    }
                }
                Phase::Returning {
                    ticks,
                    duration,
                    heading,
                    ..
                } => {
                    if *ticks >= *duration {
                        self.phase = Phase::Holding { heading: *heading };
                        self.status.stage = "holding".into();
                    } else {
                        *ticks += 1;
                    }
                }
                Phase::Holding { .. } if self.supervised => {
                    let neutral = obs
                        .q
                        .iter()
                        .zip(&profile.default_joint_pos)
                        .all(|(a, b)| (a - b).abs() <= 0.08)
                        && max_abs(&obs.qd) <= 0.1
                        && gyro_speed(obs) <= 0.1
                        && upright(obs) >= 0.98;
                    self.dwell = if neutral {
                        self.dwell.saturating_add(1)
                    } else {
                        0
                    };
                    self.status.stage = if self.dwell >= NEUTRAL_DWELL {
                        "holding_neutral_observed"
                    } else {
                        "holding"
                    }
                    .into();
                }
                Phase::Holding { .. } => {}
                Phase::Fault => return Err("standing_task_retired".into()),
            }
            Ok(())
        })();
        match result {
            Ok(()) => Ok(()),
            Err(error) => self.fail(error),
        }
    }
    pub fn status(&self) -> StandingStatus {
        self.status.clone()
    }
}
fn validate_observation(obs: &Observation) -> Result<(), String> {
    obs.validate()?;
    if obs.observed_at_ns == 0 {
        return Err("standing_observation_time_missing".into());
    }
    Ok(())
}
/// Joint/IMU envelope for choosing an entry motion.
pub(super) fn standing_envelope(profile: &RobotProfile, obs: &Observation) -> bool {
    upright(obs) >= 0.95
        && obs
            .q
            .iter()
            .zip(&profile.default_joint_pos)
            .enumerate()
            .all(|(index, (q, default))| {
                let tolerance = if index < 12 {
                    0.65
                } else if index < 14 {
                    0.5
                } else {
                    2.
                };
                (q - default).abs() <= tolerance
            })
}
fn same_observation(a: &Observation, b: &Observation) -> bool {
    a.runtime_session == b.runtime_session
        && a.sequence == b.sequence
        && a.observed_at_ns == b.observed_at_ns
        && a.valid == b.valid
        && a.source == b.source
        && a.q == b.q
        && a.qd == b.qd
        && a.gyro == b.gyro
        && a.pelvis_quaternion == b.pelvis_quaternion
}
fn geometry(
    profile: &RobotProfile,
    q: &[f32],
    qd: [f32; 22],
    heading: [f32; 4],
    height: f32,
) -> Result<MotionFrame, String> {
    let pelvis_position = [0., 0., height];
    let (anchor_position, anchor_quaternion) = profile.anchor_pose(pelvis_position, heading, q)?;
    Ok(MotionFrame {
        q: profile.canonical(q, false)?,
        qd: profile.canonical(&qd, true)?,
        pelvis_position,
        pelvis_quaternion: heading,
        anchor_position,
        anchor_quaternion,
    })
}
fn quintic(
    profile: &RobotProfile,
    start: &[f32; 22],
    ticks: usize,
    duration: usize,
) -> ([f32; 22], [f32; 22]) {
    let s = ticks as f32 / duration as f32;
    let h = if ticks >= duration {
        1.
    } else {
        s * s * s * (10. + s * (-15. + 6. * s))
    };
    let velocity = if ticks >= duration {
        0.
    } else {
        30. * s * s * (1. - s) * (1. - s) / (duration as f32 * PERIOD)
    };
    (
        std::array::from_fn(|n| start[n] + (profile.default_joint_pos[n] - start[n]) * h),
        std::array::from_fn(|n| (profile.default_joint_pos[n] - start[n]) * velocity),
    )
}
fn max_abs(values: &[f32]) -> f32 {
    values.iter().map(|x| x.abs()).fold(0., f32::max)
}
fn gyro_speed(obs: &Observation) -> f32 {
    obs.gyro.iter().map(|v| v * v).sum::<f32>().sqrt()
}
fn upright(obs: &Observation) -> f32 {
    let [_, x, y, _] = obs.pelvis_quaternion;
    1. - 2. * (x * x + y * y)
}
fn up_axis(q: [f32; 4]) -> [f32; 3] {
    rotate(inv(q), [0., 0., 1.])
}
fn heading(q: [f32; 4]) -> Result<[f32; 4], String> {
    let norm = q.iter().map(|x| x * x).sum::<f32>();
    if !norm.is_finite() || (norm - 1.).abs() > 1e-3 {
        return Err("standing_invalid_rotation".into());
    }
    let [w, x, y, z] = q;
    let forward = [1. - 2. * (y * y + z * z), 2. * (w * z + x * y)];
    if forward[0].hypot(forward[1]) < 1e-6 {
        return Err("standing_heading_degenerate".into());
    }
    let half = forward[1].atan2(forward[0]) * 0.5;
    Ok([half.cos(), 0., 0., half.sin()])
}
fn inv(q: [f32; 4]) -> [f32; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}
fn mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    let [w, x, y, z] = a;
    let [v, i, j, k] = b;
    [
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ]
}
fn rotate(q: [f32; 4], p: [f32; 3]) -> [f32; 3] {
    let r = mul(mul(q, [0., p[0], p[1], p[2]]), inv(q));
    [r[1], r[2], r[3]]
}

fn recovery_feedback_window(frames:&[MotionFrame],previous:Option<&MotionFrame>,source_first:usize,index:usize)->([MotionFrame;4],usize){
 let previous=previous.unwrap_or(&frames[0]);
 let base=if source_first+index==0 {0}else{index as isize-1};
 let window=std::array::from_fn(|i|{let offset=base+i as isize;if offset<0 {previous.clone()}else{frames[(offset as usize).min(frames.len()-1)].clone()}});
 (window,(frames.len() as isize-1-base).max(0) as usize)
}
#[cfg(test)]
mod compact_feedback_window_tests{
 use super::*;
 fn frame(x:f32)->MotionFrame{MotionFrame{q:[x;29],qd:[0.;29],pelvis_position:[0.;3],pelvis_quaternion:[1.,0.,0.,0.],anchor_position:[0.;3],anchor_quaternion:[1.,0.,0.,0.]}}
 #[test]
 fn clip_zero_first_frame_and_last_frame_follow_physics_clock(){
  let frames:Vec<_>=(0..5).map(|i|frame(i as f32)).collect();
  let(first,remaining)=recovery_feedback_window(&frames,None,0,0);assert_eq!(first.map(|f|f.q[0]),[0.,1.,2.,3.]);assert_eq!(remaining,4);
  let(second,_)=recovery_feedback_window(&frames,None,0,1);assert_eq!(second.map(|f|f.q[0]),[0.,1.,2.,3.]);
  let(last,remaining)=recovery_feedback_window(&frames,None,0,4);assert_eq!(last.map(|f|f.q[0]),[3.,4.,4.,4.]);assert_eq!(remaining,1);
 }
 #[test]
 fn selected_entry_uses_the_previous_source_frame_then_current_and_future(){
  let frames:Vec<_>=(20..25).map(|i|frame(i as f32)).collect();let previous=frame(19.);
  let(first,remaining)=recovery_feedback_window(&frames,Some(&previous),20,0);assert_eq!(first.map(|f|f.q[0]),[19.,20.,21.,22.]);assert_eq!(remaining,5);
  let(second,_)=recovery_feedback_window(&frames,Some(&previous),20,1);assert_eq!(second.map(|f|f.q[0]),[20.,21.,22.,23.]);
 }
}
#[cfg(test)]
mod timestamp_tie_tests {
    use super::*;
    use edge_core::execution::SourceKind;

    fn obs(sequence: u64, observed_at_ns: u64) -> Observation {
        Observation {
            runtime_session: "sess-1".into(),
            sequence,
            observed_at_ns,
            source: SourceKind::Native,
            valid: true,
            q: [0.; 22],
            qd: [0.; 22],
            gyro: [0.; 3],
            pelvis_quaternion: [1., 0., 0., 0.],
            linear_acceleration: None,
            motor_effort: None,
            world_odometry: None,
        }
    }

    fn task(supervised: bool, hoisted: bool) -> StandingTask {
        let frame = MotionFrame {
            q: [0.; 29],
            qd: [0.; 29],
            pelvis_position: [0., 0., 0.42],
            pelvis_quaternion: [1., 0., 0., 0.],
            anchor_position: [0.; 3],
            anchor_quaternion: [1., 0., 0., 0.],
        };
        StandingTask {
            source_clip: "c".into(),
            source_case: "case".into(),
            frames: vec![],
            feedback_previous: None,
            source_first: 0,
            reference_height: 0.42,
            hold_reference: frame,
            runtime_session: "sess-1".into(),
            phase: Phase::Holding {
                heading: [1., 0., 0., 0.],
            },
            status: StandingStatus::default(),
            prepared: None,
            entry_sequence: 100,
            entry_observed_ns: 1_000_000_000,
            last_sequence: 105,
            last_observed_ns: 1_100_000_000,
            consecutive_tied_timestamps: 0,
            dwell: 0,
            supervised,
            hoisted,
            natural_standing: true,
            supervised_origin: None,
        }
    }

    #[test]
    fn tied_timestamp_with_advancing_sequence_is_detected_and_bounded() {
        let mut t = task(true, true);
        let tied = obs(106, 1_100_000_000);
        assert!(t.observation_timestamp_tied(&tied));
        assert!(t.validate(&tied).is_ok());

        // Strict clock regression or stale sequence still fails.
        assert_eq!(
            t.validate(&obs(106, 1_099_999_999)),
            Err("standing_observation_not_fresh".into())
        );
        assert_eq!(
            t.validate(&obs(105, 1_100_000_001)),
            Err("standing_observation_not_fresh".into())
        );

        // Exhausting consecutive tied timestamp budget fails closed.
        t.consecutive_tied_timestamps = MAX_CONSECUTIVE_TIED_TIMESTAMPS;
        assert_eq!(
            t.validate(&obs(106, 1_100_000_000)),
            Err("standing_observation_not_fresh".into())
        );

        // Non-hoisted supervised trials preserve strict timestamp monotonicity.
        let strict = task(true, false);
        assert_eq!(
            strict.validate(&tied),
            Err("standing_observation_not_fresh".into())
        );
    }

    #[test]
    fn stale_prepared_goal_is_replaced_by_newer_observation_without_fault() {
        let mut perm = [-1i32; 29];
        for i in 0..22 {
            perm[i] = i as i32;
        }
        let meta = serde_json::json!({
            "robot": {
                "native_joint_names": (0..22).map(|i| format!("j{i}")).collect::<Vec<_>>(),
                "default_joint_pos": vec![0.0f32; 22],
                "action_scale": vec![1.0f32; 22],
                "translator": {
                    "perm": perm,
                    "sign": vec![1.0f32; 29],
                    "offset": vec![0.0f32; 29],
                },
                "imu_body": "pelvis",
                "anchor_body": "pelvis",
                "fk": {
                    "bodies": [{
                        "name": "pelvis",
                        "parent": -1,
                        "pos": [0.0, 0.0, 0.0],
                        "quat": [1.0, 0.0, 0.0, 0.0],
                        "joints": []
                    }],
                    "slot0": 0,
                    "anchor": 0,
                    "imu": 0,
                    "effectors": [0, 0, 0, 0]
                }
            }
        });
        let profile = RobotProfile::from_json(&meta).unwrap();
        let mut t = task(true, true);
        let stale = obs(106, 1_120_000_000);
        t.prepared = Some((stale, [0.; 670]));
        // Advance with a newer observation without calling `published()` for seq 106.
        let newer = obs(107, 1_140_000_000);
        // `validate` passes and `prepared` is cleared instead of faulting with
        // `standing_publication_pending`.
        let result = t.goal_with_root(&profile, &newer, newer.pelvis_quaternion);
        assert!(result.is_ok(), "unexpected error: {:?}", result.err());
        assert!(!matches!(t.phase, Phase::Fault));
        assert_eq!(t.prepared.as_ref().map(|(o, _)| o.sequence), Some(107));
    }
}
