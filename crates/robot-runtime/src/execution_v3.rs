//! V3 SDK owner, publication adapter and authenticated TCP runtime service.
//! Qualification never crosses the wire. TCP connection loss fences the episode;
//! the independently ticking owner executes the locally qualified finite exit.
use crate::blinkmorph_execution::{CycleOutput, HumanPermit, RuntimeGate, RuntimePermit, State};
use edge_core::{execution::*, execution_wire::*};
use std::{
    net::{SocketAddr, TcpListener, TcpStream},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc::{self, SyncSender},
        Arc,
    },
    thread,
    time::Duration,
};

pub type RuntimeClock = Arc<dyn Fn() -> u64 + Send + Sync>;

pub trait Publisher {
    fn is_physical(&self) -> bool;

    /// Raw SDK telemetry for an explicitly read-only endpoint, never a control observation.
    fn readonly_diagnostics(&mut self, _now: u64) -> Result<serde_json::Value, String> {
        Err("readonly_diagnostics_unavailable".into())
    }
    fn attach_audit(&mut self, _audit: Arc<edge_core::audit::Journal>) {}
    fn control_deadline_ns(&self) -> Option<u64> {
        None
    }
    fn execution_diagnostics(&self, _now: u64) -> Option<serde_json::Value> {
        None
    }
    fn stop_confirmation_basis(&self) -> StopConfirmationBasis {
        StopConfirmationBasis::VerifiedMeasurement
    }
    /// Physical implementations must bind the selected stable task/clip to local
    /// evidence before Prepare. Simulation publishers may accept arbitrary tasks.
    fn validate_binding(&self, _binding: &Binding, _now: u64) -> Result<(), String> {
        if self.is_physical() {
            Err("physical_binding_validation_required".into())
        } else {
            Ok(())
        }
    }
    /// Optional additional mode loaded from the publisher's trusted local configuration.
    fn alternate_qualification(&self, _now: u64) -> Option<Qualification> {
        None
    }
    fn observe(&mut self, runtime_session: &str, now: u64) -> Result<Observation, String>;
    /// Return exactly what the SDK accepted, after final local hardware protection.
    fn publish(&mut self, target: &Target, now: u64, deadline_ns: u64)
        -> Result<[f32; 22], String>;
    /// True requires measured stop confirmation; publish success alone is insufficient.
    fn protective_exit(&mut self, profile: &str, deadline: u64, now: u64) -> Result<bool, String>;
}
#[derive(Default)]
pub struct MockPublisher {
    pub publications: u64,
    pub fail_publish: bool,
    pub fail_stop: bool,
    sequence: u64,
    q: [f32; 22],
}
impl MockPublisher {
    pub fn new() -> Self {
        Self::default()
    }
}
impl Publisher for MockPublisher {
    fn is_physical(&self) -> bool {
        false
    }
    fn observe(&mut self, runtime_session: &str, now: u64) -> Result<Observation, String> {
        self.sequence += 1;
        Ok(Observation {
            runtime_session: runtime_session.into(),
            sequence: self.sequence,
            observed_at_ns: now,
            source: SourceKind::Synthetic,
            valid: true,
            q: self.q,
            qd: [0.; 22],
            gyro: [0.; 3],
            pelvis_quaternion: [1., 0., 0., 0.],
            linear_acceleration: None,
            motor_effort: None,
            world_odometry: None,
        })
    }
    fn publish(&mut self, t: &Target, _now: u64, _deadline_ns: u64) -> Result<[f32; 22], String> {
        if self.fail_publish {
            return Err("mock_sdk_publish_failure".into());
        }
        self.publications += 1;
        self.q = t.native_target;
        Ok(self.q)
    }
    fn protective_exit(
        &mut self,
        profile: &str,
        _deadline: u64,
        _now: u64,
    ) -> Result<bool, String> {
        if profile != "mock-finite-stop" || self.fail_stop {
            return Err("mock_stop_failed_or_profile_invalid".into());
        }
        Ok(true)
    }
}
pub struct ChannelRuntime<P: Publisher> {
    read_only: bool,
    diagnostics: Option<serde_json::Value>,
    clock: Option<RuntimeClock>,
    audit: Option<Arc<edge_core::audit::Journal>>,
    last_target: Option<Target>,
    gate: RuntimeGate,
    publisher: P,
    runtime_session: String,
    qualification: Option<Qualification>,
    trusted_source: Option<SourceBinding>,
    binding: Option<Binding>,
    observation: Option<Observation>,
    delivered_observations: std::collections::VecDeque<Observation>,
    last_observed_ns: u64,
    last_issued_ns: u64,
    last_receipt: Option<Receipt>,
    last_error: Option<String>,
    last_diagnostics_ns: u64,
}
impl ChannelRuntime<MockPublisher> {
    /// Explicit synthetic qualification for loopback software tests only.
    pub fn mock(session: &str, now: u64) -> Result<Self, String> {
        Self::mock_configured(session, now, "mock-hardware", "mock-model")
    }
    pub fn mock_configured(
        session: &str,
        now: u64,
        hardware_profile: &str,
        model_package: &str,
    ) -> Result<Self, String> {
        let q = Qualification {
            robot_id: "q1".into(),
            hardware_profile: hardware_profile.into(),
            model_package: model_package.into(),
            mode: Mode::Motion,
            validation_id: "synthetic-software-only".into(),
            stop_profile: "mock-finite-stop".into(),
            valid_until_ns: now.saturating_add(86_400_000_000_000),
            max_target_age_ns: 80_000_000,
            max_observation_age_ns: 100_000_000,
            max_source_age_ns: 80_000_000,
            max_operator_lease_ns: 200_000_000,
            protective_exit_ns: 100_000_000,
            lower: [-4.; 22],
            upper: [4.; 22],
            max_command_delta: [0.; 22],
        };
        let mut rt = Self::new(session, MockPublisher::new(), Some(q), None)?;
        rt.poll(now);
        Ok(rt)
    }
}
impl<P: Publisher> ChannelRuntime<P> {
    /// This constructor is runtime-local. Only trusted local code may supply q/source.
    pub fn new(
        session: &str,
        publisher: P,
        qualification: Option<Qualification>,
        trusted_source: Option<SourceBinding>,
    ) -> Result<Self, String> {
        let clock = if publisher.is_physical() {
            Some(Arc::new(monotonic_ns) as RuntimeClock)
        } else {
            None
        };
        Ok(Self {
            read_only: false,
            diagnostics: None,
            clock,
            audit: None,
            last_target: None,
            gate: RuntimeGate::new(session)?,
            publisher,
            runtime_session: session.into(),
            qualification,
            trusted_source,
            binding: None,
            observation: None,
            delivered_observations: std::collections::VecDeque::with_capacity(16),
            last_observed_ns: 0,
            last_issued_ns: 0,
            last_receipt: None,
            last_error: None,
            last_diagnostics_ns: 0,
        })
    }
    /// No qualification, observation, SDK command sink, or physical stop claim.
    pub fn read_only(session: &str, publisher: P) -> Result<Self, String> {
        let mut runtime = Self::new(session, publisher, None, None)?;
        runtime.read_only = true;
        Ok(runtime)
    }
    /// Deterministic clocks are for simulation/tests. Physical embeddings must
    /// supply the same live monotonic clock to owner and SDK publisher.
    pub fn with_clock(mut self, clock: RuntimeClock) -> Self {
        self.clock = Some(clock);
        self
    }
    fn fresh_now(&self, fallback: u64) -> u64 {
        self.clock.as_ref().map_or(fallback, |clock| clock())
    }
    pub fn with_audit(mut self, audit: Arc<edge_core::audit::Journal>) -> Self {
        self.publisher.attach_audit(audit.clone());
        self.audit = Some(audit);
        self
    }
    fn audit_event(&self, event: &str, at: u64, detail: serde_json::Value) -> Result<(), String> {
        if let Some(audit) = &self.audit {
            let important = !matches!(
                event,
                "observation" | "sdk_attempt" | "sdk_return" | "target_received" | "request_result"
            ) || ["error", "sdk_error", "gate_error"]
                .iter()
                .any(|key| detail.get(key).is_some_and(|v| !v.is_null()));
            if !important && audit.is_info_only() {
                return audit.check();
            }
            // Keep raw observations once per new sample and targets at reception;
            // subsequent checkpoints refer to their sequence instead of copying arrays.
            let row = serde_json::json!({"version":3,"component":"runtime","event":event,"at_ns":at,"state":self.state(),"reason":self.gate.reason(),"binding":self.binding,"target_sequence":self.last_target.as_ref().map(|t|t.sequence),"observation_sequence":self.observation.as_ref().map(|o|o.sequence),"observation":if event=="observation"{self.observation.as_ref()}else{None},"detail":detail});
            if important {
                audit.record_critical(row)
            } else {
                audit.record(row)
            }
        } else if self.publisher.is_physical() {
            Err("physical_runtime_audit_required".into())
        } else {
            Ok(())
        }
    }
    fn audit_or_stop(&mut self, event: &str, at: u64, detail: serde_json::Value) -> bool {
        match self.audit_event(event, at, detail) {
            Ok(()) => true,
            Err(e) => {
                self.last_error = Some(e);
                self.gate.fence(self.fresh_now(at));
                false
            }
        }
    }
    pub fn state(&self) -> &'static str {
        if self.read_only {
            return "read_only";
        }
        match self.gate.state() {
            State::Disarmed => "disarmed",
            State::Ready => "ready",
            State::ActiveMotion => "active_motion",
            State::ActiveHuman => "active_human",
            State::Stopping => "stopping",
        }
    }
    fn execution_diagnostics(&self, now: u64) -> Option<serde_json::Value> {
        let value = self
            .publisher
            .execution_diagnostics(now)
            .unwrap_or_else(|| serde_json::json!({}));
        Some(self.decorate_diagnostics(value, now))
    }
    fn decorate_diagnostics(&self, mut value: serde_json::Value, now: u64) -> serde_json::Value {
        value["execution_identity"] = serde_json::json!({"runtime_session":self.runtime_session,"highest_control_epoch":self.gate.highest_control_epoch().to_string(),"active_control_epoch":self.binding.as_ref().map(|b|b.control_epoch.to_string()),"task_id":self.binding.as_ref().map(|b|b.task_id.clone())});
        let state = self.gate.state();
        value["runtime_state"] = self.state().into();
        // Report the live writer, even when an SDK telemetry cache stopped
        // updating before the write failure. Cached "healthy" is insufficient.
        if let Some(audit) = &self.audit {
            value["audit_logging"] = audit.status();
        }
        value["task_transition_supported"] = true.into();
        value["human_h1_source"] = serde_json::json!(self.trusted_source);
        if let Some(source) = &self.trusted_source {
            // Epochs exceed JavaScript's exact integer range.
            value["human_h1_source"]["calibration_epoch"] = source.calibration_epoch.to_string().into();
        }
        let alternate = self.publisher.alternate_qualification(now);
        value["human_h1_transition_configured"] = (self.trusted_source.is_some()
            && alternate.as_ref().is_some_and(|q| q.mode == Mode::HumanH1))
        .into();
        if let Some(q) = alternate
            .as_ref()
            .or(self.qualification.as_ref())
            .filter(|q| q.mode == Mode::HumanH1)
        {
            value["human_h1_limits"] = serde_json::json!({
                "max_target_age_ns": q.max_target_age_ns,
                "max_observation_age_ns": q.max_observation_age_ns,
                "max_source_age_ns": q.max_source_age_ns,
                "max_operator_lease_ns": q.max_operator_lease_ns,
            });
        }
        if state == State::Stopping {
            let reason = "runtime_stopping";
            value["authority"]["model_writable"] = false.into();
            value["authority"]["fault"] = serde_json::Value::Null;
            for key in ["blockers", "model_blockers"] {
                let list = if key == "blockers" {
                    &mut value[key]
                } else {
                    &mut value["authority"][key]
                };
                if !list.is_array() {
                    *list = serde_json::json!([]);
                }
                list.as_array_mut().unwrap().push(reason.into());
            }
        }
        value
    }
    fn cycle_diagnostics(&self, now: u64) -> Option<serde_json::Value> {
        // poll() already refreshes hardware diagnostics every 20 ms. Permit and
        // Target still perform their original ownership/data/publication checks;
        // avoid repeating filesystem/DDS graph diagnostics just for the reply.
        if let Some(value) = self.diagnostics.as_ref().filter(|value| {
            now.saturating_sub(self.last_diagnostics_ns) < 20_000_000
                && !matches!(value["runtime_state"].as_str(), Some("stopping"))
        }) {
            // Identity, gate state, live audit health and faults are never cached.
            return Some(self.decorate_diagnostics(value.clone(), now));
        }
        self.execution_diagnostics(now)
    }
    pub fn disconnect(&mut self, now: u64) {
        if self.read_only {
            return;
        }
        let now = self.fresh_now(now);
        self.audit_or_stop("disconnect_fence", now, serde_json::json!({}));
        self.gate.fence(now);
        self.poll(now);
    }
    pub fn poll(&mut self, now: u64) {
        let now = self.fresh_now(now);
        if self.read_only {
            if self.diagnostics.is_none() || now.saturating_sub(self.last_observed_ns) >= 20_000_000
            {
                match self.publisher.readonly_diagnostics(now) {
                    Ok(value) => {
                        self.diagnostics = Some(value);
                        self.last_error = None;
                    }
                    Err(error) => {
                        self.diagnostics = None;
                        self.last_error = Some(error);
                    }
                }
                self.last_observed_ns = self.fresh_now(now);
            }
            return;
        }
        if self
            .publisher
            .control_deadline_ns()
            .is_some_and(|deadline| now >= deadline)
        {
            self.last_error = Some("supervised_trial_ten_second_window_expired".into());
            self.gate.fence(now);
        }
        if self.diagnostics.is_none() || now.saturating_sub(self.last_diagnostics_ns) >= 20_000_000
        {
            self.diagnostics = self.execution_diagnostics(now);
            self.last_diagnostics_ns = now;
        }
        if let Some(audit) = &self.audit {
            if let Err(e) = audit.check() {
                self.last_error = Some(e);
                self.gate.fence(now);
            }
        }
        if self.observation.is_none() || now.saturating_sub(self.last_observed_ns) >= 2_000_000 {
            match self
                .publisher
                .observe(&self.runtime_session, now)
                .and_then(|o| {
                    o.validate()?;
                    if o.runtime_session != self.runtime_session
                        || o.observed_at_ns > self.fresh_now(now)
                        || self.observation.as_ref().is_some_and(|old| {
                            o.sequence < old.sequence || o.observed_at_ns < old.observed_at_ns
                        })
                    {
                        return Err("runtime_sensor_identity_or_clock".into());
                    }
                    Ok(o)
                }) {
                Ok(o) => {
                    // A repeated SDK sample is not a new observation. Keep its
                    // original timestamp/data so it cannot acquire fresh age merely
                    // because we polled again or its provider attached receipt time.
                    if self
                        .observation
                        .as_ref()
                        .is_none_or(|old| o.sequence > old.sequence)
                    {
                        self.observation = Some(o);
                        self.audit_or_stop(
                            "observation",
                            self.fresh_now(now),
                            serde_json::json!({}),
                        );
                    }
                    self.last_observed_ns = self.fresh_now(now);
                }
                Err(e) => {
                    self.audit_or_stop(
                        "observation_error",
                        self.fresh_now(now),
                        serde_json::json!({"error":e}),
                    );
                    self.last_error = Some(e);
                    self.observation = None;
                    self.gate.fence(self.fresh_now(now));
                }
            }
        }
        let now = self.fresh_now(now);
        match self.gate.cycle(now) {
            CycleOutput::Command(t) => {
                // Gate expiry checks have already run. Only a newly accepted
                // policy target may trigger an SDK handoff; polling is not a target.
                if self.last_receipt.as_ref().is_some_and(|r| {
                    r.sequence == t.sequence
                        && r.binding == t.binding
                        && r.stage == ReceiptStage::SdkPublished
                }) {
                    return;
                }
                let deadline = self.gate.publication_deadline_ns().unwrap_or(now);
                if !self.audit_or_stop(
                    "sdk_attempt",
                    now,
                    serde_json::json!({"effective_deadline_ns":deadline}),
                ) {
                    return;
                }
                let published = self.publisher.publish(&t, now, deadline);
                let finished = self.fresh_now(now);
                let commanded = published.as_ref().ok().copied();
                let sdk_error = published.as_ref().err().cloned();
                let receipt = match published {
                    Ok(commanded) => self
                        .gate
                        .report_publish(t.sequence, true, commanded, finished),
                    Err(e) => {
                        self.last_error = Some(e);
                        self.gate
                            .report_publish(t.sequence, false, [0.; 22], finished)
                    }
                };
                let gate_error = receipt.as_ref().err().cloned();
                if let Ok(receipt) = receipt {
                    self.last_receipt = Some(receipt);
                } else if sdk_error.is_none() {
                    self.last_error = gate_error.clone();
                }
                self.audit_or_stop("sdk_return",finished,serde_json::json!({"commanded_native":commanded,"sdk_error":sdk_error,"gate_error":gate_error,"receipt":self.last_receipt,"effective_deadline_ns":deadline}));
            }
            CycleOutput::ProtectiveExit {
                stop_profile,
                deadline_ns,
                ..
            } => {
                self.audit_or_stop(
                    "stop_attempt",
                    now,
                    serde_json::json!({"stop_profile":stop_profile,"deadline_ns":deadline_ns}),
                );
                let measured = self
                    .publisher
                    .protective_exit(&stop_profile, deadline_ns, now);
                let finished = self.fresh_now(now);
                let observed_stopped = measured.as_ref().is_ok_and(|stopped| *stopped);
                let stop_basis = self.publisher.stop_confirmation_basis();
                match measured {
                    Ok(true) => {
                        if let Err(e) = self.gate.complete_stop(finished, true) {
                            self.last_error = Some(e);
                        } else {
                            self.binding = None;
                        }
                    }
                    Ok(false) => {}
                    Err(e) => {
                        self.gate.force_disarm(&e);
                        self.binding = None;
                        self.last_error = Some(e);
                    }
                }
                self.audit_or_stop("stop_confirmation",finished,serde_json::json!({"observed_stopped":observed_stopped,"confirmation_basis":stop_basis,"measured_stopped":if stop_basis==StopConfirmationBasis::VerifiedMeasurement{Some(observed_stopped)}else{None},"device_reported":false,"deadline_ns":deadline_ns,"error":self.last_error}));
                if self.gate.state() == State::Disarmed {
                    self.last_target = None;
                }
            }
            CycleOutput::Disarmed => {
                self.binding = None;
                self.last_target = None;
            }
            _ => {}
        }
    }
    fn validate_human_binding(&self, binding: &Binding) -> Result<(), String> {
        if binding.mode == Mode::HumanH1
            && (!self.publisher.is_physical()
                || self.trusted_source.as_ref() != binding.source.as_ref())
        {
            return Err("trusted_native_source_binding_required".into());
        }
        Ok(())
    }
    pub fn handle(&mut self, request: Request, now: u64) -> Response {
        self.poll(now);
        let now = self.fresh_now(now);
        if self.read_only {
            return Response {
                prepared_binding: None,
                read_only: true,
                diagnostics: self.diagnostics.clone(),
                runtime_session: self.runtime_session.clone(),
                runtime_received_ns: now,
                state: "read_only".into(),
                observation: None,
                receipt: None,
                stopped: false,
                stop_confirmation_basis: None,
                error: if matches!(request, Request::Observe) {
                    self.last_error.clone()
                } else {
                    Some("runtime_read_only".into())
                },
            };
        }
        let mut target_sequence = None;
        let cycle_request = matches!(
            &request,
            Request::Permit { .. } | Request::Target { .. } | Request::PermitAndTarget { .. }
        );
        let allocate_epoch = matches!(&request, Request::PrepareNext { .. });
        let mut prepared_binding = None;
        let result = (|| -> Result<(), String> {
            match request {
                Request::Observe => Ok(()),
                Request::RefreshHumanSource { source } => {
                    if !self.publisher.is_physical() {
                        return Err("trusted_native_source_binding_required".into());
                    }
                    let previous = self.trusted_source.as_ref()
                        .ok_or("human_h1_source_not_configured")?;
                    if previous == &source { return Ok(()); }
                    if !previous.accepts_reconnection(&source) {
                        return Err("human_h1_reconnect_identity_mismatch".into());
                    }
                    if self.binding.as_ref().is_some_and(|b| b.mode == Mode::HumanH1)
                        && matches!(self.gate.state(), State::Ready | State::ActiveHuman)
                    {
                        return Err("human_h1_reconnect_requires_hold".into());
                    }
                    self.audit_event("human_h1_source_reconnected", now,
                        serde_json::json!({"previous":previous,"source":source,"publishes_target":false}))?;
                    self.trusted_source = Some(source);
                    self.diagnostics = self.execution_diagnostics(now);
                    Ok(())
                }
                Request::Transition {
                    binding,
                    next_binding,
                } => {
                    if self.binding.as_ref() != Some(&binding) {
                        return Err("transition_owner_mismatch".into());
                    }
                    self.publisher.validate_binding(&next_binding, now)?;
                    let _hold_origin = if next_binding.task_id == edge_core::execution::HUMAN_H1_HOLD_TASK {
                        if binding.mode != Mode::HumanH1 || next_binding.mode != Mode::Motion {
                            return Err("human_hold_requires_active_h1".into());
                        }
                        Some(self.last_receipt.as_ref()
                            .filter(|receipt| receipt.binding == binding
                                && receipt.stage == edge_core::execution::ReceiptStage::SdkPublished)
                            .and_then(|receipt| receipt.commanded_native)
                            .ok_or("human_hold_requires_sdk_publication")?)
                    } else {
                        None
                    };
                    let next_qualification = if binding.mode != next_binding.mode {
                        match (
                            binding.mode,
                            binding.task_id.as_str(),
                            next_binding.mode,
                            next_binding.task_id.as_str(),
                        ) {
                            (
                                Mode::Motion,
                                "standing_neutral" | "standing_half_squat" | edge_core::execution::HUMAN_H1_HOLD_TASK,
                                Mode::HumanH1,
                                "human_h1",
                            )
                            | (Mode::HumanH1, "human_h1", Mode::Motion, "standing_neutral" | edge_core::execution::HUMAN_H1_HOLD_TASK) => {}
                            _ => return Err("mode_transition_requires_standing_or_human_h1_task".into()),
                        }
                        self.validate_human_binding(&next_binding)?;
                        if !self.publisher.is_physical()
                            || self.observation.as_ref()
                                .is_none_or(|o| o.source != SourceKind::Native)
                        {
                            return Err("native_robot_observation_required".into());
                        }
                        let alternate = self.publisher
                            .alternate_qualification(now)
                            .ok_or("local_mode_transition_qualification_required")?;
                        let primary = self.qualification.as_ref()
                            .ok_or("local_qualification_required")?;
                        Some(if primary.mode == next_binding.mode {
                            primary.clone()
                        } else {
                            alternate
                        })
                    } else {
                        None
                    };
                    self.audit_event(
                        "task_transition",
                        now,
                        serde_json::json!({"from":binding,"to":next_binding}),
                    )?;
                    if let Some(qualification) = next_qualification {
                        self.gate.transition_mode(&binding, next_binding.clone(), qualification, now)?;
                    } else {
                        self.gate.transition(&binding, next_binding.clone(), now)?;
                    }
                    self.binding = Some(next_binding.clone());
                    self.last_target = None;
                    self.last_receipt = None;
                    if let Some(debug) = self.audit.as_ref().and_then(|audit| audit.debug()) {
                        let applied = next_binding.clone();
                        debug.record(move || Arc::new(serde_json::json!({
                            "event":"task_transition_applied","from":binding,"to":applied
                        })));
                    }
                    prepared_binding = Some(next_binding);
                    Ok(())
                }
                Request::Prepare { binding } | Request::PrepareNext { binding } => {
                    if binding.task_id == edge_core::execution::HUMAN_H1_HOLD_TASK {
                        return Err("human_hold_requires_active_h1".into());
                    }
                    if self.publisher.is_physical() {
                        self.audit
                            .as_ref()
                            .ok_or("physical_runtime_audit_required")?
                            .check()?;
                    }
                    self.publisher.validate_binding(&binding, now)?;
                    self.validate_human_binding(&binding)?;
                    if self.publisher.is_physical()
                        && self
                            .observation
                            .as_ref()
                            .is_none_or(|o| o.source != SourceKind::Native)
                    {
                        return Err("native_robot_observation_required".into());
                    }
                    let q = self.qualification.as_ref()
                        .filter(|q| q.mode == binding.mode)
                        .cloned()
                        .or_else(|| {
                            self.publisher.alternate_qualification(now)
                                .filter(|q| q.mode == binding.mode)
                        })
                        .ok_or("local_qualification_required")?;
                    let binding = if allocate_epoch {
                        self.gate.prepare_next(binding, q, now)?
                    } else {
                        self.gate.prepare(binding.clone(), q, now)?;
                        binding
                    };
                    prepared_binding = allocate_epoch.then(|| binding.clone());
                    self.binding = Some(binding);
                    self.last_error = None;
                    self.last_receipt = None;
                    self.audit_event("prepared", now, serde_json::json!({}))?;
                    Ok(())
                }
                Request::Permit {
                    binding,
                    operator_expires_ns,
                    human,
                } => {
                    if self.binding.as_ref() != Some(&binding) {
                        return Err("permit_identity_mismatch".into());
                    }
                    let o = self
                        .observation
                        .as_ref()
                        .ok_or("robot_observation_missing")?;
                    let human = match (human, binding.source.as_ref()) {
                        (None, None) => None,
                        (Some(h), Some(s)) if self.trusted_source.as_ref() == Some(s) => {
                            Some(HumanPermit {
                                source: s.clone(),
                                sample_sequence: h.sample_sequence,
                                oldest_sample_at_ns: h.oldest_sample_at_ns,
                                all_five_valid: h.all_five_valid,
                                deadman_pressed: h.deadman_pressed,
                            })
                        }
                        _ => return Err("untrusted_human_permit".into()),
                    };
                    // The service called us only after authenticated identity/deadline/clock checks.
                    let issued = now;
                    if issued <= self.last_issued_ns {
                        return Err("permit_time_not_advancing".into());
                    }
                    self.gate.update_permit(
                        RuntimePermit {
                            binding,
                            issued_at_ns: issued,
                            operator_expires_ns,
                            operator_authorized: true,
                            observation_sequence: o.sequence,
                            observed_at_ns: o.observed_at_ns,
                            observation_valid: o.valid,
                            clock_mapping_verified: true,
                            human,
                        },
                        now,
                    )?;
                    self.last_issued_ns = issued;
                    Ok(())
                }
                Request::Target { target } => {
                    target_sequence = Some(target.sequence);
                    self.audit_event("target_received", now, serde_json::json!({"target":target}))?;
                    self.gate.submit(target.clone(), now)?;
                    self.last_target = Some(target);
                    self.poll(now);
                    // poll() can reject the SDK handoff and enter stopping.
                    // Return that first cause instead of a successful response
                    // with no publication receipt.
                    if self.gate.state() == State::Stopping {
                        return Err(self
                            .last_error
                            .clone()
                            .unwrap_or_else(|| self.gate.reason().into()));
                    }
                    Ok(())
                }
                Request::PermitAndTarget {
                    operator_expires_ns,
                    human,
                    target,
                } => {
                    let binding = target.binding.clone();
                    if self.binding.as_ref() != Some(&binding) {
                        return Err("permit_identity_mismatch".into());
                    }
                    let o = self
                        .observation
                        .as_ref()
                        .filter(|obs| obs.sequence == target.observation_sequence)
                        .or_else(|| {
                            self.delivered_observations
                                .iter()
                                .rev()
                                .find(|obs| obs.sequence == target.observation_sequence)
                        })
                        .ok_or("permit_observation_sequence_mismatch")?
                        .clone();
                    let human = match (human, binding.source.as_ref()) {
                        (None, None) => None,
                        (Some(h), Some(s)) if self.trusted_source.as_ref() == Some(s) => {
                            Some(HumanPermit {
                                source: s.clone(),
                                sample_sequence: h.sample_sequence,
                                oldest_sample_at_ns: h.oldest_sample_at_ns,
                                all_five_valid: h.all_five_valid,
                                deadman_pressed: h.deadman_pressed,
                            })
                        }
                        _ => return Err("untrusted_human_permit".into()),
                    };
                    let issued = now;
                    if issued <= self.last_issued_ns {
                        return Err("permit_time_not_advancing".into());
                    }
                    self.gate.update_permit(
                        RuntimePermit {
                            binding,
                            issued_at_ns: issued,
                            operator_expires_ns,
                            operator_authorized: true,
                            observation_sequence: o.sequence,
                            observed_at_ns: o.observed_at_ns,
                            observation_valid: o.valid,
                            clock_mapping_verified: true,
                            human,
                        },
                        now,
                    )?;
                    self.last_issued_ns = issued;
                    target_sequence = Some(target.sequence);
                    self.audit_event("target_received", now, serde_json::json!({"target":target}))?;
                    self.gate.submit(target.clone(), now)?;
                    self.last_target = Some(target);
                    self.poll(now);
                    if self.gate.state() == State::Stopping {
                        return Err(self
                            .last_error
                            .clone()
                            .unwrap_or_else(|| self.gate.reason().into()));
                    }
                    Ok(())
                }
                Request::Fence { binding } => {
                    if self.binding.as_ref() != Some(&binding) {
                        return Err("fence_identity_mismatch".into());
                    }
                    self.audit_or_stop("fence", now, serde_json::json!({}));
                    self.gate.fence(now);
                    self.poll(now);
                    Ok(())
                }
            }
        })();
        let mut error = result.err();
        if !self.audit_or_stop(
            "request_result",
            self.fresh_now(now),
            serde_json::json!({"error":error}),
        ) {
            error = self.last_error.clone();
        }
        let receipt = target_sequence.and_then(|s| {
            self.last_receipt
                .as_ref()
                .filter(|r| r.sequence == s)
                .cloned()
        });
        if let Some(obs) = self.observation.clone() {
            if self
                .delivered_observations
                .back()
                .is_none_or(|last| last.sequence != obs.sequence)
            {
                if self.delivered_observations.len() >= 16 {
                    self.delivered_observations.pop_front();
                }
                self.delivered_observations.push_back(obs);
            }
        }
        Response {
            prepared_binding,
            read_only: false,
            diagnostics: if cycle_request && error.is_none()
                && matches!(self.gate.state(), State::Ready | State::ActiveMotion | State::ActiveHuman) {
                self.cycle_diagnostics(self.fresh_now(now))
            } else {
                self.execution_diagnostics(self.fresh_now(now))
            },
            runtime_session: self.runtime_session.clone(),
            runtime_received_ns: now,
            state: self.state().into(),
            observation: self.observation.clone(),
            receipt,
            stopped: self.gate.state() == State::Disarmed,
            stop_confirmation_basis: Some(self.publisher.stop_confirmation_basis()),
            error,
        }
    }
}

pub struct ServerConfig {
    pub principal: String,
    pub key: Vec<u8>,
    pub allow_non_loopback: bool,
}
enum Event {
    Request {
        request: Request,
            reply: SyncSender<Response>,
    },
    Disconnect,
}
fn network_connection(
    mut stream: TcpStream,
    session: &str,
    config: &ServerConfig,
    events: &SyncSender<Event>,
    quit: &AtomicBool,
) -> Result<(), String> {
    stream.set_nodelay(true).map_err(|e| e.to_string())?;
    stream
        .set_read_timeout(Some(Duration::from_millis(200)))
        .map_err(|e| e.to_string())?;
    stream
        .set_write_timeout(Some(Duration::from_millis(100)))
        .map_err(|e| e.to_string())?;
    let connection = format!("{:032x}", rand::random::<u128>());
    let r0 = monotonic_ns();
    write_frame(
        &mut stream,
        &Envelope {
            version: WIRE_VERSION,
            connection: connection.clone(),
            principal: "runtime".into(),
            sequence: 1,
            sent_at_ns: r0,
            expires_at_ns: r0.saturating_add(MAX_REQUEST_LEASE_NS),
            echo: None,
            body: Message::Challenge {
                runtime_session: session.into(),
            },
        },
        &config.key,
    )?;
    let hello = read_frame(&mut stream, &config.key)?;
    let r3 = monotonic_ns();
    let echo = hello.echo.as_ref().ok_or("execution_clock_echo_required")?;
    if hello.connection != connection
        || hello.principal != config.principal
        || hello.sequence != 1
        || !matches!(hello.body, Message::Hello)
        || hello.expires_at_ns <= r3
        || hello.expires_at_ns > r0.saturating_add(MAX_REQUEST_LEASE_NS)
        || echo.runtime_sent_ns != r0
    {
        return Err("execution_handshake_identity_or_deadline".into());
    }
    let mut mapping =
        ClockMapping::from_exchange(r0, echo.client_received_ns, hello.sent_at_ns, r3, r3)?;
    let mut last_client_sent = hello.sent_at_ns;
    let mut last_sent = monotonic_ns();
    write_frame(
        &mut stream,
        &Envelope {
            version: WIRE_VERSION,
            connection: connection.clone(),
            principal: "runtime".into(),
            sequence: 2,
            sent_at_ns: last_sent,
            expires_at_ns: last_sent.saturating_add(MAX_REQUEST_LEASE_NS),
            echo: None,
            body: Message::Welcome {
                runtime_session: session.into(),
                runtime_challenge_ns: r0,
                client_received_ns: echo.client_received_ns,
                client_sent_ns: hello.sent_at_ns,
                runtime_received_ns: r3,
            },
        },
        &config.key,
    )?;
    let mut replay = ReplayGuard::default();
    replay.accept(1)?;
    while !quit.load(Ordering::Acquire) {
        {
            match stream.peek(&mut [0u8; 1]) {
                Err(error) if matches!(error.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => continue,
                Err(error) => return Err(error.to_string()),
                Ok(0) => return Err("execution_peer_closed".into()),
                Ok(_) => {}
            }
        }
        let f = read_frame(&mut stream, &config.key)?;
        let now = monotonic_ns();
        if f.connection != connection || f.principal != config.principal {
            return Err("execution_peer_or_connection_mismatch".into());
        }
        replay.accept(f.sequence)?;
        let echo = f.echo.as_ref().ok_or("execution_clock_echo_required")?;
        if echo.runtime_sent_ns != last_sent {
            return Err("execution_clock_challenge_expired".into());
        }
        if f.sent_at_ns < last_client_sent || echo.client_received_ns < last_client_sent {
            return Err("execution_client_clock_regression".into());
        }
        let sample = ClockMapping::from_exchange(
            last_sent,
            echo.client_received_ns,
            f.sent_at_ns,
            now,
            now,
        )?;
        mapping.refine(sample, now)?;
        last_client_sent = f.sent_at_ns;
        let Message::Request(request) = f.body else {
            return Err("execution_request_required".into());
        };
        let (tx, rx) = mpsc::sync_channel(1);
        events
            .try_send(Event::Request {
                request,
                reply: tx,
            })
            .map_err(|_| "execution_ingress_full".to_string())?;
        let response = loop {
            match rx.recv_timeout(Duration::from_millis(100)) {
                Ok(response) => break response,
                Err(mpsc::RecvTimeoutError::Timeout) if !quit.load(Ordering::Acquire) => continue,
                Err(error) => return Err(error.to_string()),
            }
        };
        last_sent = monotonic_ns();
        write_frame(
            &mut stream,
            &Envelope {
                version: WIRE_VERSION,
                connection: connection.clone(),
                principal: "runtime".into(),
                sequence: f
                    .sequence
                    .checked_add(1)
                    .ok_or("execution_sequence_overflow")?,
                sent_at_ns: last_sent,
                expires_at_ns: last_sent.saturating_add(MAX_REQUEST_LEASE_NS),
                echo: None,
                body: Message::Response(response),
            },
            &config.key,
        )?;
    }
    Ok(())
}
/// One SDK owner polls at nominal 500Hz and wakes immediately for a request.
/// Network I/O remains on its own thread; no catch-up burst is scheduled.
pub fn serve<P: Publisher>(
    listener: TcpListener,
    mut runtime: ChannelRuntime<P>,
    config: ServerConfig,
    quit: Arc<AtomicBool>,
) -> Result<(), String> {
    if config.key.len() < 32 || config.principal.is_empty() || config.principal == "runtime" {
        return Err("invalid_execution_server_identity_or_key".into());
    }
    if !listener
        .local_addr()
        .map_err(|e| e.to_string())?
        .ip()
        .is_loopback()
        && !config.allow_non_loopback
    {
        return Err("non_loopback_execution_requires_explicit_config".into());
    }
    runtime.clock = Some(Arc::new(monotonic_ns));
    listener.set_nonblocking(true).map_err(|e| e.to_string())?;
    let config = Arc::new(config);
    let (tx, rx) = mpsc::sync_channel(1);
    let active = Arc::new(AtomicBool::new(false));
    let mut worker: Option<thread::JoinHandle<()>> = None;
    let mut reported_state = runtime.state().to_owned();
    while !quit.load(Ordering::Acquire) {
        runtime.poll(monotonic_ns());
        if runtime.state() != reported_state {
            eprintln!(
                "execution state {} -> {}; reason={}; error={:?}",
                reported_state,
                runtime.state(),
                runtime.gate.reason(),
                runtime.last_error
            );
            reported_state = runtime.state().to_owned();
        }
        if !active.load(Ordering::Acquire) {
            if let Some(w) = worker.take() {
                let _: Result<(), _> = w.join();
            }
            if let Ok((stream, _)) = listener.accept() {
                active.store(true, Ordering::Release);
                let active = active.clone();
                let config = config.clone();
                let events = tx.clone();
                let quit = quit.clone();
                let session = runtime.runtime_session.clone();
                worker = Some(thread::spawn(move || {
                    if let Err(error) =
                        network_connection(stream, &session, &config, &events, &quit)
                    {
                        eprintln!("execution v3 connection closed: {error}");
                    }
                    // Blocking here ensures disconnect fencing precedes any new session.
                    let _ = events.send(Event::Disconnect);
                    active.store(false, Ordering::Release);
                }));
            }
        }
        for slot in 0..4 {
            // Wake on a serial Permit/Target instead of making each RPC wait
            // for another fixed 2ms sleep. With no traffic the same 2ms owner
            // polling period remains; there is no busy wait.
            let event = if slot == 0 {
                rx.recv_timeout(Duration::from_millis(2)).ok()
            } else {
                rx.try_recv().ok()
            };
            match event {
                Some(Event::Request {
                    request,
                    reply,
                }) => {
                    let now = monotonic_ns();
                    let response = runtime.handle(request, now);
                    let _ = reply.try_send(response);
                }
                Some(Event::Disconnect) => runtime.disconnect(monotonic_ns()),
                None => break,
            }
        }
    }
    runtime.disconnect(monotonic_ns());
    // The gate owns the finite qualified deadline; wait until disarmed.
    while runtime.state() == "stopping" {
        runtime.poll(monotonic_ns());
        thread::sleep(Duration::from_millis(2));
    }
    if let Some(audit) = &runtime.audit {
        audit.check()?;
    }
    Ok(())
}
pub fn default_address() -> SocketAddr {
    "127.0.0.1:9733".parse().unwrap()
}

#[cfg(test)]
mod trial_authority_tests {
    use super::*;
    #[test]
    fn cycle_diagnostics_reuse_hardware_snapshot_but_publish_fault_is_immediate() {
        use std::cell::Cell;
        use std::rc::Rc;
        struct Counted {
            mock: MockPublisher,
            reads: Rc<Cell<usize>>,
        }
        impl Publisher for Counted {
            fn is_physical(&self)->bool{false}
            fn execution_diagnostics(&self,_:u64)->Option<serde_json::Value>{
                self.reads.set(self.reads.get()+1);
                Some(serde_json::json!({"publish_failure":self.mock.fail_publish,"authority":{"model_writable":true},"blockers":[]}))
            }
            fn observe(&mut self,s:&str,n:u64)->Result<Observation,String>{self.mock.observe(s,n)}
            fn publish(&mut self,t:&Target,n:u64,d:u64)->Result<[f32;22],String>{self.mock.publish(t,n,d)}
            fn protective_exit(&mut self,p:&str,d:u64,n:u64)->Result<bool,String>{self.mock.protective_exit(p,d,n)}
        }
        let template=ChannelRuntime::mock("diagnostic-cache",1).unwrap();
        let reads=Rc::new(Cell::new(0));
        let mut runtime=ChannelRuntime::new("diagnostic-cache",Counted{mock:MockPublisher::new(),reads:reads.clone()},template.qualification,None).unwrap();
        let b=Binding{robot_id:"q1".into(),hardware_profile:"mock-hardware".into(),model_package:"mock-model".into(),runtime_session:"diagnostic-cache".into(),control_epoch:1,task_id:"task".into(),task_generation:1,model_generation:1,mode:Mode::Motion,source:None};
        assert!(runtime.handle(Request::Prepare{binding:b.clone()},10).error.is_none());
        let before=reads.get();
        let permit=runtime.handle(Request::Permit{binding:b.clone(),operator_expires_ns:100_000_000,human:None},20);
        assert!(permit.error.is_none());assert_eq!(reads.get(),before);
        assert_eq!(permit.diagnostics.as_ref().unwrap()["execution_identity"]["task_id"],"task");
        let target=Target{version:3,binding:b.clone(),sequence:1,observation_sequence:permit.observation.unwrap().sequence,source_sequence:None,
            deadlines:edge_core::execution::Deadlines{generated_at_ns:21,target_expires_ns:80_000_000,observation_expires_ns:90_000_000,operator_expires_ns:100_000_000,source_expires_ns:None},native_target:[0.;22],policy_action:[0.;29],moving:false};
        let published=runtime.handle(Request::Target{target:target.clone()},22);
        assert!(published.error.is_none());assert_eq!(reads.get(),before);
        assert_eq!(published.diagnostics.unwrap()["runtime_state"],"active_motion");
        runtime.publisher.mock.fail_publish=true;
        let permit=runtime.handle(Request::Permit{binding:b,operator_expires_ns:100_000_000,human:None},2_000_040);
        let mut next=target;next.sequence=2;next.observation_sequence=permit.observation.unwrap().sequence;next.deadlines.generated_at_ns=2_000_041;
        let failed=runtime.handle(Request::Target{target:next},2_000_042);
        assert!(failed.error.as_deref().is_some_and(|e|e.contains("mock_sdk_publish_failure")));
        assert_eq!(failed.diagnostics.unwrap()["publish_failure"],true);
        assert!(reads.get()>before);
    }
    #[test]
    fn pc_reconnect_updates_only_enrolled_stream_without_preparing_or_publishing() {
        struct Physical;
        impl Publisher for Physical {
            fn is_physical(&self) -> bool { true }
            fn observe(&mut self, _: &str, _: u64) -> Result<Observation,String> { Err("offline_fixture".into()) }
            fn publish(&mut self, _: &Target, _: u64, _: u64) -> Result<[f32;22],String> { panic!("reconnect published") }
            fn protective_exit(&mut self, _: &str, _: u64, _: u64) -> Result<bool,String> { panic!("reconnect stopped") }
        }
        let source = SourceBinding { input_profile: edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME.into(),
            source_id: "pico".into(), device_id: "headset".into(), stream_id: "old".into(),
            calibration_id: "field".into(), calibration_hash: "hash".into(), calibration_epoch: 1,
            kind: SourceKind::Native };
        let dir = std::env::temp_dir().join(format!("pico-bind-{}",rand::random::<u64>()));
        std::fs::create_dir(&dir).unwrap();
        let audit = Arc::new(edge_core::audit::Journal::open(&dir.join("audit"), 1_048_576).unwrap());
        let mut rt = ChannelRuntime::new("bind-fixture", Physical, None, Some(source.clone())).unwrap().with_audit(audit);
        let mut next = source.clone(); next.stream_id = "new".into();
        let response = rt.handle(Request::RefreshHumanSource { source: next.clone() }, 10);
        assert_eq!(response.error, None);
        assert_eq!(response.state, "disarmed");
        assert!(rt.binding.is_none());
        assert_eq!(rt.trusted_source, Some(next.clone()));
        assert_eq!(response.diagnostics.unwrap()["human_h1_source"]["stream_id"], "new");
        for field in ["device", "calibration", "epoch", "kind", "profile", "empty_stream"] {
            let mut bad = next.clone();
            match field {
                "device" => bad.device_id = "other".into(),
                "calibration" => bad.calibration_hash = "other".into(),
                "epoch" => bad.calibration_epoch += 1,
                "kind" => bad.kind = SourceKind::Replay,
                "profile" => bad.input_profile = edge_core::mocap_v2::PROFILE.into(),
                _ => bad.stream_id.clear(),
            }
            assert_eq!(rt.handle(Request::RefreshHumanSource { source: bad }, 11).error.as_deref(),
                Some("human_h1_reconnect_identity_mismatch"));
            assert_eq!(rt.trusted_source, Some(next.clone()));
        }
        drop(rt);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn human_reference_hold_accepts_live_balance_corrections() {
        let mut runtime = ChannelRuntime::mock("hold-fixture", 1).unwrap();
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: "mock-hardware".into(),
            model_package: "mock-model".into(),
            runtime_session: "hold-fixture".into(),
            control_epoch: 1,
            task_id: HUMAN_H1_HOLD_TASK.into(),
            task_generation: 2,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        let rejected = runtime.handle(Request::Prepare { binding: binding.clone() }, 10);
        assert_eq!(rejected.error.as_deref(), Some("human_hold_requires_active_h1"));

        // Seed the successful handoff for this nonphysical publisher.
        runtime.gate.prepare(binding.clone(), runtime.qualification.clone().unwrap(), 11).unwrap();
        runtime.binding = Some(binding.clone());
        let observation = runtime.handle(Request::Permit {
            binding: binding.clone(), operator_expires_ns: 300, human: None,
        }, 20).observation.unwrap();
        let target = Target {
            version: 3,
            binding,
            sequence: 1,
            observation_sequence: observation.sequence,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: 21,
                target_expires_ns: 200,
                observation_expires_ns: 200,
                operator_expires_ns: 300,
                source_expires_ns: None,
            },
            native_target: [0.13; 22],
            policy_action: [0.; 29],
            moving: false,
        };
        let corrected = runtime.handle(Request::Target { target: target.clone() }, 22);
        assert_eq!(corrected.error, None);
        assert_eq!(corrected.receipt.unwrap().commanded_native, Some([0.13;22]));
        assert_eq!(runtime.publisher.publications, 1);

    }

    struct DiagnosticPublisher(MockPublisher);
    impl Publisher for DiagnosticPublisher {
        fn is_physical(&self) -> bool {
            false
        }
        fn execution_diagnostics(&self, _: u64) -> Option<serde_json::Value> {
            Some(
                serde_json::json!({"blockers":[],"authority":{"model_writable":true,"model_blockers":[],"fault":null}}),
            )
        }
        fn observe(&mut self, s: &str, n: u64) -> Result<Observation, String> {
            self.0.observe(s, n)
        }
        fn publish(&mut self, t: &Target, n: u64, d: u64) -> Result<[f32; 22], String> {
            self.0.publish(t, n, d)
        }
        fn protective_exit(&mut self, p: &str, d: u64, n: u64) -> Result<bool, String> {
            self.0.protective_exit(p, d, n)
        }
    }
    #[test]
    fn serial_observation_inference_handoff_accepts_slow_compute_with_live_sdk_feedback() {
        for _ in 0..2 {
            let mut runtime = ChannelRuntime::mock("serial-fixture", 1).unwrap();
            runtime.gate = RuntimeGate::new("serial-fixture")
                .unwrap()
                ;
            let binding = Binding {
                robot_id: "q1".into(),
                hardware_profile: "mock-hardware".into(),
                model_package: "mock-model".into(),
                runtime_session: "serial-fixture".into(),
                control_epoch: 1,
                task_id: "serial".into(),
                task_generation: 1,
                model_generation: 1,
                mode: Mode::Motion,
                source: None,
            };
            assert!(runtime
                .handle(
                    Request::Prepare {
                        binding: binding.clone()
                    },
                    10
                )
                .error
                .is_none());
            let o = runtime
                .handle(
                    Request::Permit {
                        binding: binding.clone(),
                        operator_expires_ns: 180_000_000,
                        human: None,
                    },
                    20,
                )
                .observation
                .unwrap();
            // A 150ms calculation on observation A while current SDK feedback
            // keeps arriving. Input A is never relabeled as a newer observation.
            for now in [50_000_000, 100_000_000, 150_000_000] {
                runtime.poll(now);
            }
            let target = Target {
                version: 3,
                binding: binding.clone(),
                sequence: 1,
                observation_sequence: o.sequence,
                source_sequence: None,
                deadlines: Deadlines {
                    generated_at_ns: 150_000_001,
                    target_expires_ns: 179_000_000,
                    observation_expires_ns: 180_000_000,
                    operator_expires_ns: 180_000_000,
                    source_expires_ns: None,
                },
                native_target: [0.1; 22],
                policy_action: [0.; 29],
                moving: true,
            };
            let response = runtime.handle(Request::Target { target }, 150_000_002);
            assert!(response.error.is_none(), "{:?}", response.error);
            assert_eq!(runtime.publisher.publications, 1);
            {
                let b = runtime.handle(
                    Request::Permit {
                        binding: binding.clone(),
                        operator_expires_ns: 330_000_000,
                        human: None,
                    },
                    160_000_000,
                );
                assert!(b.error.is_none());
                assert!(b.observation.unwrap().sequence > o.sequence);
                assert!(
                    runtime
                        .handle(Request::Fence { binding }, 160_000_001)
                        .stopped
                );
                assert_eq!(runtime.publisher.publications, 1);
            }
        }
    }
    #[test]
    fn log_writer_failure_does_not_stop_continuous_policy_targets_or_explicit_stop() {
        let dir =
            std::env::temp_dir().join(format!("runtime-log-failure-{}", rand::random::<u64>()));
        std::fs::create_dir(&dir).unwrap();
        let audit = Arc::new(
            edge_core::audit::Journal::open_operational_rotating(&dir.join("audit"), 1, 2).unwrap(),
        );
        audit
            .record(serde_json::json!({"force":"writer_failure"}))
            .unwrap();
        for _ in 0..1000 {
            if audit.status()["healthy"] == false {
                break;
            }
            thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(audit.status()["healthy"], false);
        let mut runtime = ChannelRuntime::mock("logging-fixture", 1)
            .unwrap()
            .with_audit(audit.clone());
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: "mock-hardware".into(),
            model_package: "mock-model".into(),
            runtime_session: "logging-fixture".into(),
            control_epoch: 1,
            task_id: "standing".into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        assert!(runtime
            .handle(
                Request::Prepare {
                    binding: binding.clone()
                },
                10
            )
            .error
            .is_none());
        for seq in 1..=1000 {
            let now = seq * 20_000_000;
            let p = runtime.handle(
                Request::Permit {
                    binding: binding.clone(),
                    operator_expires_ns: now + 100_000_000,
                    human: None,
                },
                now,
            );
            let o = p.observation.unwrap();
            let target = Target {
                version: 3,
                binding: binding.clone(),
                sequence: seq,
                observation_sequence: o.sequence,
                source_sequence: None,
                deadlines: Deadlines {
                    generated_at_ns: now + 1,
                    target_expires_ns: now + 60_000_000,
                    observation_expires_ns: now + 100_000_000,
                    operator_expires_ns: now + 100_000_000,
                    source_expires_ns: None,
                },
                native_target: [0.1; 22],
                policy_action: [0.; 29],
                moving: false,
            };
            let response = runtime.handle(Request::Target { target }, now + 2);
            assert!(response.error.is_none(), "{:?}", response.error);
            assert_eq!(runtime.state(), "active_motion");
        }
        assert_eq!(runtime.publisher.publications, 1000);
        assert!(
            runtime
                .handle(Request::Fence { binding }, 20_000_000_003)
                .stopped
        );
        drop(runtime);
        drop(audit);
        std::fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn sdk_handoff_happens_once_and_explicit_fence_stops_without_frame_expiry() {
        let mut runtime = ChannelRuntime::mock("trial-diagnostics", 1).unwrap();
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: "mock-hardware".into(),
            model_package: "mock-model".into(),
            runtime_session: "trial-diagnostics".into(),
            control_epoch: 1,
            task_id: "fixture".into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        runtime.handle(
            Request::Prepare {
                binding: binding.clone(),
            },
            10,
        );
        let permit = runtime.handle(
            Request::Permit {
                binding: binding.clone(),
                operator_expires_ns: 80_000_000,
                human: None,
            },
            20,
        );
        let o = permit.observation.unwrap();
        let mut target = Target {
            version: 3,
            binding: binding.clone(),
            sequence: 1,
            observation_sequence: o.sequence,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: 21,
                target_expires_ns: 60_000_000,
                observation_expires_ns: 80_000_000,
                operator_expires_ns: 80_000_000,
                source_expires_ns: None,
            },
            native_target: [0.1; 22],
            policy_action: [0.; 29],
            moving: true,
        };
        assert!(runtime
            .handle(
                Request::Target {
                    target: target.clone()
                },
                22
            )
            .error
            .is_none());
        for n in [1_000_000, 2_000_000, 3_000_000] {
            runtime.poll(n);
        }
        assert_eq!(runtime.publisher.publications, 1);
        let p = runtime.handle(
            Request::Permit {
                binding,
                operator_expires_ns: 80_000_000,
                human: None,
            },
            4_000_000,
        );
        target.sequence = 2;
        target.observation_sequence = p.observation.unwrap().sequence;
        target.deadlines.generated_at_ns = 4_000_001;
        assert!(runtime
            .handle(Request::Target { target }, 4_000_002)
            .error
            .is_none());
        assert_eq!(runtime.publisher.publications, 2);
        runtime.poll(5_000_000);
        assert_eq!(runtime.publisher.publications, 2);
        runtime.poll(60_000_001);
        assert_eq!(runtime.state(), "active_motion");
        assert_eq!(runtime.publisher.publications, 2);
        runtime.poll(80_000_001);
        assert_eq!(runtime.state(),"active_motion");
        runtime.disconnect(80_000_002);
        runtime.poll(80_000_003);
        assert_eq!(runtime.state(),"disarmed");
        assert_eq!(runtime.publisher.publications, 2);
    }
    #[test]
    fn allocated_prepare_returns_binding_and_observe_reports_retired_epoch() {
        let mut runtime = ChannelRuntime::mock("trial-diagnostics", 1).unwrap();
        let binding = Binding {
            robot_id: "q1".into(),
            hardware_profile: "mock-hardware".into(),
            model_package: "mock-model".into(),
            runtime_session: "trial-diagnostics".into(),
            control_epoch: 1,
            task_id: "fixture".into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        let prepared = runtime.handle(
            Request::PrepareNext {
                binding: binding.clone(),
            },
            10,
        );
        assert!(prepared.error.is_none(), "{:?}", prepared.error);
        let allocated = prepared.prepared_binding.unwrap();
        assert_eq!(allocated.control_epoch, 1);
        let busy = runtime.handle(
            Request::PrepareNext {
                binding: binding.clone(),
            },
            11,
        );
        assert_eq!(busy.error.as_deref(), Some("runtime_not_disarmed"));
        let stopped = runtime.handle(Request::Fence { binding: allocated }, 12);
        assert!(stopped.stopped);
        let observed = runtime.handle(Request::Observe, 13);
        let identity = &observed.diagnostics.unwrap()["execution_identity"];
        assert_eq!(identity["highest_control_epoch"], "1");
        assert!(identity["active_control_epoch"].is_null());
        let next = runtime
            .handle(Request::PrepareNext { binding }, 14)
            .prepared_binding
            .unwrap();
        assert_eq!(next.control_epoch, 2);
    }
    #[test]
    fn failed_exit_disarms_cleanly_and_remains_recoverable_after_fresh_feedback() {
        let template = ChannelRuntime::mock("trial-diagnostics", 1).unwrap();
        let mut publisher = MockPublisher::new();
        publisher.fail_stop = true;
        let mut r = ChannelRuntime::new(
            "trial-diagnostics",
            DiagnosticPublisher(publisher),
            template.qualification,
            None,
        )
        .unwrap();
        let b = Binding {
            robot_id: "q1".into(),
            hardware_profile: "mock-hardware".into(),
            model_package: "mock-model".into(),
            runtime_session: "trial-diagnostics".into(),
            control_epoch: 1,
            task_id: "fixture".into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        assert!(r
            .handle(Request::Prepare { binding: b.clone() }, 10)
            .error
            .is_none());
        r.handle(Request::Fence { binding: b.clone() }, 20);
        assert_eq!(r.state(), "disarmed");
        let response = r.handle(Request::Observe, 3_000_000);
        assert!(response.observation.is_some());
        let d = response.diagnostics.unwrap();
        assert_eq!(d["authority"]["model_writable"], true);
        assert_eq!(d["authority"]["fault"], serde_json::Value::Null);
        let mut next = b;
        next.control_epoch = 2;
        assert!(r
            .handle(Request::Prepare { binding: next }, 3_000_010)
            .error
            .is_none());
    }
    #[test]
    fn permit_and_target_publishes_in_single_round_trip_using_delivered_observation() {
        let mut r = ChannelRuntime::mock("single-rpc", 1).unwrap();
        let b = Binding {
            robot_id: "q1".into(),
            hardware_profile: "mock-hardware".into(),
            model_package: "mock-model".into(),
            runtime_session: "single-rpc".into(),
            control_epoch: 1,
            task_id: "dance".into(),
            task_generation: 1,
            model_generation: 1,
            mode: Mode::Motion,
            source: None,
        };
        let prep = r.handle(Request::Prepare { binding: b.clone() }, 10);
        assert!(prep.error.is_none());
        let obs1 = prep.observation.expect("initial observation");
        // Intervening Observe replies advance observation sequence, but the ring buffer
        // still retains obs1 so an in-flight PermitAndTarget never fails with sequence mismatch.
        let _ = r.handle(Request::Observe, 3_000_000);
        // Advance runtime clock past 2ms so poll() inside PermitAndTarget observes a newer sequence.
        let now = 6_000_000;
        let t = Target {
            version: VERSION,
            binding: b.clone(),
            sequence: 1,
            observation_sequence: obs1.sequence,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: now,
                target_expires_ns: now + 40_000_000,
                observation_expires_ns: now + 100_000_000,
                operator_expires_ns: now + 100_000_000,
                source_expires_ns: None,
            },
            native_target: [0.1; 22],
            policy_action: [0.0; 29],
            moving: true,
        };
        let reply = r.handle(
            Request::PermitAndTarget {
                operator_expires_ns: now + 100_000_000,
                human: None,
                target: t,
            },
            now,
        );
        assert!(reply.error.is_none(), "unexpected error: {:?}", reply.error);
        let receipt = reply.receipt.expect("receipt");
        assert_eq!(receipt.stage, ReceiptStage::SdkPublished);
        assert_eq!(receipt.sequence, 1);
        let obs2 = reply.observation.expect("next observation");
        assert!(obs2.sequence > obs1.sequence);
    }
}
