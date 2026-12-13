//! SDK-independent BlinkMorph execution gate. A future authenticated v3 bridge
//! supplies targets; runtime-local observation/source/control checks supply permits.
//! The old v2 ROS publisher is deliberately not wired to this new contract.
use edge_core::execution::*;

#[derive(Clone, Debug)]
pub struct HumanPermit {
    pub source: SourceBinding,
    pub sample_sequence: u64,
    /// Conservative oldest sample time, mapped into this runtime's monotonic domain.
    pub oldest_sample_at_ns: u64,
    pub all_five_valid: bool,
    pub deadman_pressed: bool,
}
/// Trusted runtime-side inputs, not deserializable from a policy Target. A native
/// source validator and control authority must provide these independently.
#[derive(Clone, Debug)]
pub struct RuntimePermit {
    pub binding: Binding,
    pub issued_at_ns: u64,
    pub operator_expires_ns: u64,
    pub operator_authorized: bool,
    pub observation_sequence: u64,
    pub observed_at_ns: u64,
    pub observation_valid: bool,
    pub clock_mapping_verified: bool,
    pub human: Option<HumanPermit>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Disarmed,
    Ready,
    ActiveMotion,
    ActiveHuman,
    Stopping,
}
#[derive(Clone, Debug, PartialEq)]
pub enum CycleOutput {
    Waiting,
    Command(Box<Target>),
    /// Caller must execute the named, independently qualified finite stop routine.
    /// It must never reinterpret this as permission to repeat the last policy target.
    ProtectiveExit {
        stop_profile: String,
        deadline_ns: u64,
        reason: String,
    },
    Disarmed,
}
pub struct RuntimeGate {
    runtime_session: String,
    state: State,
    binding: Option<Binding>,
    qualification: Option<Qualification>,
    permit: Option<RuntimePermit>,
    target: Option<Target>,
    highest_control_epoch: u64,
    last_sequence: u64,
    last_observation_sequence: u64,
    last_source_sequence: u64,
    last_published_sequence: u64,
    last_now_ns: u64,
    stop_deadline_ns: u64,
    reason: String,
}
fn age(at: u64, now: u64, max: u64) -> bool {
    now.checked_sub(at).is_some_and(|v| v < max)
}
impl RuntimeGate {
    pub fn new(runtime_session: &str) -> Result<Self, String> {
        if runtime_session.is_empty()
            || runtime_session.len() > 256
            || runtime_session.chars().any(char::is_control)
        {
            return Err("invalid_runtime_session".into());
        }
        Ok(Self {
            runtime_session: runtime_session.into(),
            state: State::Disarmed,
            binding: None,
            qualification: None,
            permit: None,
            target: None,
            highest_control_epoch: 0,
            last_sequence: 0,
            last_observation_sequence: 0,
            last_source_sequence: 0,
            last_published_sequence: 0,
            last_now_ns: 0,
            stop_deadline_ns: 0,
            reason: String::new(),
        })
    }
    pub fn highest_control_epoch(&self) -> u64 { self.highest_control_epoch }
    pub fn prepare_next(&mut self, mut binding: Binding, q: Qualification, now: u64) -> Result<Binding, String> {
        binding.control_epoch = self.highest_control_epoch.checked_add(1).ok_or("execution_epoch_exhausted")?;
        self.prepare(binding.clone(), q, now)?;
        Ok(binding)
    }
    pub fn state(&self) -> State {
        self.state
    }
    pub fn transition(&mut self, from: &Binding, next: Binding, now:u64)->Result<(),String>{
        self.clock(now)?;
        next.validate()?;
        self.latch_existing_expiry(now)?;
        if self.binding.as_ref()!=Some(from) || !matches!(self.state,State::Ready|State::ActiveMotion|State::ActiveHuman) {
            return Err("transition_owner_or_state_mismatch".into());
        }
        let mut expected=from.clone();expected.task_id=next.task_id.clone();expected.task_generation=next.task_generation;
        if expected!=next || next.task_generation<=from.task_generation {return Err("transition_identity_mismatch".into());}
        self.qualification.as_ref().ok_or("qualification_missing")?.validate_for(&next,now)?;
        if let Some(p)=&mut self.permit {p.binding=next.clone();}
        self.binding=Some(next);self.target=None;self.state=State::Ready;
        Ok(())
    }
    pub fn transition_mode(
        &mut self,
        from: &Binding,
        next: Binding,
        qualification: Qualification,
        now: u64,
    ) -> Result<(), String> {
        self.clock(now)?;
        self.latch_existing_expiry(now)?;
        next.validate()?;
        qualification.validate_for(&next, now)?;
        let mut expected = from.clone();
        expected.task_id = next.task_id.clone();
        expected.task_generation = next.task_generation;
        expected.mode = next.mode;
        expected.source = next.source.clone();
        if self.binding.as_ref() != Some(from)
            || !matches!(self.state, State::ActiveMotion | State::ActiveHuman)
            || self.last_published_sequence == 0
            || expected != next
            || from.mode == next.mode
            || next.task_generation <= from.task_generation
        {
            return Err("mode_transition_identity_or_state_mismatch".into());
        }
        self.permit.as_ref().ok_or("permit_missing")?;
        self.binding = Some(next);
        self.qualification = Some(qualification);
        self.permit = None;
        self.target = None;
        self.last_source_sequence = 0;
        self.state = State::Ready;
        Ok(())
    }
    /// A serial inference carries task qualification, not per-frame expiry.
    pub fn publication_deadline_ns(&self) -> Option<u64> {
        self.qualification.as_ref().map(|q|q.valid_until_ns)
    }
    pub fn reason(&self) -> &str {
        &self.reason
    }
    fn clock(&mut self, now: u64) -> Result<(), String> {
        if now < self.last_now_ns {
            self.force_disarm("runtime_clock_regression");
            return Err(self.reason.clone());
        }
        self.last_now_ns = now;
        Ok(())
    }
    /// Safely disarm and record the reason without entering a permanent fault lockout.
    pub fn force_disarm(&mut self, reason: &str) {
        self.state = State::Disarmed;
        self.binding = None;
        self.qualification = None;
        self.target = None;
        self.permit = None;
        self.reason = reason.into();
    }
    pub fn prepare(&mut self, b: Binding, q: Qualification, now: u64) -> Result<(), String> {
        self.clock(now)?;
        if self.state != State::Disarmed {
            return Err("runtime_not_disarmed".into());
        }
        b.validate()?;
        q.validate_for(&b, now)?;
        if b.runtime_session != self.runtime_session
            || b.control_epoch <= self.highest_control_epoch
        {
            return Err("retired_execution_epoch_or_runtime".into());
        }
        self.highest_control_epoch = b.control_epoch;
        self.binding = Some(b);
        self.qualification = Some(q);
        self.target = None;
        self.permit = None;
        self.last_sequence = 0;
        self.last_observation_sequence = 0;
        self.last_source_sequence = 0;
        self.last_published_sequence = 0;
        self.state = State::Ready;
        self.reason.clear();
        Ok(())
    }
    fn check_permit(&self, p: &RuntimePermit, now: u64) -> Result<(), String> {
        let b = self.binding.as_ref().ok_or("execution_not_prepared")?;
        let q = self.qualification.as_ref().ok_or("qualification_missing")?;
        if &p.binding != b || p.issued_at_ns > now || p.observed_at_ns > p.issued_at_ns {
            return Err("permit_identity_or_time_invalid".into());
        }
        if now >= q.valid_until_ns {
            return Err("qualification_expired".into());
        }
        if !p.operator_authorized
            || p.operator_expires_ns
                .checked_sub(p.issued_at_ns)
                .is_none_or(|v| v > q.max_operator_lease_ns)
        {
            return Err("operator_permit_expired_or_invalid".into());
        }
        if !p.clock_mapping_verified {
            return Err("clock_mapping_unverified".into());
        }
        if !p.observation_valid
            || p.observation_sequence == 0
            || !age(p.observed_at_ns, p.issued_at_ns, q.max_observation_age_ns)
        {
            return Err("robot_observation_stale_or_invalid".into());
        }
        match (b.mode, &b.source, &p.human) {
            (Mode::Motion, None, None) => Ok(()),
            (Mode::HumanH1, Some(source), Some(h))
                if source == &h.source
                    && h.source.kind == SourceKind::Native
                    && h.sample_sequence > 0
                    && h.all_five_valid
                    && h.deadman_pressed
                    && h.oldest_sample_at_ns <= p.issued_at_ns
                    && (!source.uses_packet_expiry()
                        || age(h.oldest_sample_at_ns, p.issued_at_ns, q.max_source_age_ns)) =>
            {
                Ok(())
            }
            _ => Err("human_input_or_deadman_invalid".into()),
        }
    }
    /// Check live task inputs and any not-yet-published target before ingress.
    /// A consumed target's input deadlines constrain its one SDK handoff, not
    /// the next inference on a newer permit. Live permit expiry still latches.
    fn latch_existing_expiry(&mut self, now: u64) -> Result<(), String> {
        if !matches!(
            self.state,
            State::Ready | State::ActiveMotion | State::ActiveHuman
        ) {
            return Ok(());
        }
        let active = matches!(self.state, State::ActiveMotion | State::ActiveHuman);
        let invalid = if active && (self.permit.is_none() || self.target.is_none()) {
            Some("active_episode_missing_permit_or_target".to_string())
        } else {
            self.permit
                .as_ref()
                .and_then(|p| self.check_permit(p, now).err())
        };
        if let Some(reason) = invalid {
            self.start_stop(now, &reason);
            return Err(reason);
        }
        Ok(())
    }
    pub fn update_permit(&mut self, p: RuntimePermit, now: u64) -> Result<(), String> {
        self.clock(now)?;
        self.latch_existing_expiry(now)?;
        if !matches!(
            self.state,
            State::Ready | State::ActiveMotion | State::ActiveHuman
        ) {
            return Err("execution_not_armed".into());
        }
        if self.permit.as_ref().is_some_and(|old| {
            p.issued_at_ns <= old.issued_at_ns
                || p.observation_sequence < old.observation_sequence
                || match (&old.human, &p.human) {
                    (Some(old), Some(new)) => new.sample_sequence < old.sample_sequence,
                    _ => false,
                }
        }) {
            return Err("permit_replay_or_out_of_order".into());
        }
        if let Err(e) = self.check_permit(&p, now) {
            self.start_stop(now, &e);
            return Err(e);
        }
        self.permit = Some(p);
        Ok(())
    }
    pub fn submit(&mut self, t: Target, now: u64) -> Result<Receipt, String> {
        self.clock(now)?;
        self.latch_existing_expiry(now)?;
        if !matches!(
            self.state,
            State::Ready | State::ActiveMotion | State::ActiveHuman
        ) {
            return Err("execution_not_armed".into());
        }
        if self.binding.as_ref() != Some(&t.binding) {
            return Err("target_identity_mismatch".into());
        }
        if let Err(e) = t.validate() {
            self.start_stop(now, &e);
            return Err(e);
        }
        if t.sequence <= self.last_sequence
            || t.observation_sequence <= self.last_observation_sequence
            || t.source_sequence
                .is_some_and(|v| v <= self.last_source_sequence)
        {
            return Err("duplicate_or_out_of_order_target".into());
        }
        let p = self.permit.as_ref().ok_or("permit_missing")?;
        if let Err(e) = self.check_permit(p, now) {
            self.start_stop(now, &e);
            return Err(e);
        }
        let q = self.qualification.as_ref().ok_or("qualification_missing")?;
        let d = &t.deadlines;
        if t.observation_sequence != p.observation_sequence
            || t.source_sequence != p.human.as_ref().map(|h| h.sample_sequence)
        {
            return Err("target_sample_identity_mismatch".into());
        }
        if d.generated_at_ns > now
            || d.generated_at_ns < p.observed_at_ns
            || p.human
                .as_ref()
                .is_some_and(|h| d.generated_at_ns < h.oldest_sample_at_ns)

        {
            self.start_stop(now, "target_deadline_invalid");
            return Err("target_deadline_invalid".into());
        }
        if t.native_target
            .iter()
            .enumerate()
            .any(|(i, v)| *v < q.lower[i] || *v > q.upper[i])
        {
            self.start_stop(now, "target_outside_qualified_limits");
            return Err("target_outside_qualified_limits".into());
        }
        self.last_sequence = t.sequence;
        self.last_observation_sequence = t.observation_sequence;
        if let Some(seq) = t.source_sequence {
            self.last_source_sequence = seq;
        }
        self.state = match t.binding.mode {
            Mode::Motion => State::ActiveMotion,
            Mode::HumanH1 => State::ActiveHuman,
        };
        let receipt = Receipt {
            version: VERSION,
            binding: t.binding.clone(),
            sequence: t.sequence,
            stage: ReceiptStage::Accepted,
            at_ns: now,
            commanded_native: None,
        };
        self.target = Some(t);
        Ok(receipt)
    }
    fn start_stop(&mut self, now: u64, reason: &str) {
        if matches!(self.state, State::Disarmed | State::Stopping) {
            return;
        }
        let duration = self
            .qualification
            .as_ref()
            .map(|q| q.protective_exit_ns)
            .unwrap_or(0);
        self.target = None;
        self.permit = None;
        self.stop_deadline_ns = now.saturating_add(duration);
        self.reason = reason.into();
        self.state = State::Stopping;
    }
    pub fn fence(&mut self, now: u64) {
        if self.clock(now).is_ok() {
            self.start_stop(now, "task_fenced");
        }
    }
    pub fn cycle(&mut self, now: u64) -> CycleOutput {
        if self.clock(now).is_err() {
            return CycleOutput::Disarmed;
        }
        let _ = self.latch_existing_expiry(now);
        match self.state {
            State::ActiveMotion | State::ActiveHuman => match self.target.as_ref() {
                Some(t) if t.sequence <= self.last_published_sequence => CycleOutput::Waiting,
                Some(t) => CycleOutput::Command(Box::new(t.clone())),
                None => {
                    self.start_stop(now, "active_target_missing");
                    CycleOutput::ProtectiveExit {
                        stop_profile: self
                            .qualification
                            .as_ref()
                            .map(|q| q.stop_profile.clone())
                            .unwrap_or_default(),
                        deadline_ns: self.stop_deadline_ns,
                        reason: self.reason.clone(),
                    }
                }
            },
            State::Stopping if now >= self.stop_deadline_ns => {
                // Bounded damping window finished; disarm cleanly so the system remains recoverable without restart.
                self.force_disarm("stop_window_elapsed");
                CycleOutput::Disarmed
            }
            State::Stopping => CycleOutput::ProtectiveExit {
                stop_profile: self
                    .qualification
                    .as_ref()
                    .map(|q| q.stop_profile.clone())
                    .unwrap_or_default(),
                deadline_ns: self.stop_deadline_ns,
                reason: self.reason.clone(),
            },
            State::Disarmed => CycleOutput::Disarmed,
            State::Ready => CycleOutput::Waiting,
        }
    }
    /// The SDK owner supplies independently checked measured stop confirmation.
    pub fn complete_stop(&mut self, now: u64, measured_stopped: bool) -> Result<(), String> {
        self.clock(now)?;
        if self.state != State::Stopping || !measured_stopped {
            return Err("measured_stop_confirmation_required".into());
        }
        if now >= self.stop_deadline_ns {
            self.reason = "stop_completed_after_deadline".into();
        }
        self.state = State::Disarmed;
        self.binding = None;
        self.qualification = None;
        self.permit = None;
        self.target = None;
        Ok(())
    }
    /// A successful API call proves SDK publication only; not device acknowledgement.
    pub fn report_publish(
        &mut self,
        sequence: u64,
        success: bool,
        commanded: [f32; NATIVE_JOINTS],
        now: u64,
    ) -> Result<Receipt, String> {
        if !matches!(self.cycle(now), CycleOutput::Command(_)) {
            return Err("publication_without_current_permit".into());
        }
        let t = self.target.as_ref().ok_or("active_target_missing")?;
        if sequence != t.sequence || sequence < self.last_published_sequence {
            return Err("publication_sequence_mismatch".into());
        }
        let q = self.qualification.as_ref().ok_or("qualification_missing")?;
        if !success
            || commanded.iter().enumerate().any(|(i, v)| {
                let span = q.upper[i] - q.lower[i];
                let full_span_soft = q.max_command_delta[i] >= span * 0.99;
                !v.is_finite()
                    || *v < q.lower[i]
                    || *v > q.upper[i]
                    || (!full_span_soft
                        && (*v - t.native_target[i]).abs() > q.max_command_delta[i])
            })
        {
            self.start_stop(now, "sdk_publication_failed_or_diverged");
            return Err("sdk_publication_failed_or_diverged".into());
        }
        self.last_published_sequence = sequence;
        Ok(Receipt {
            version: VERSION,
            binding: t.binding.clone(),
            sequence,
            stage: ReceiptStage::SdkPublished,
            at_ns: now,
            commanded_native: Some(commanded),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn task_transition_keeps_owner_and_sequences_without_a_stop_or_replay(){
        let (mut g,b)=active(Mode::Motion);
        g.report_publish(1,true,target(&b).native_target,101).unwrap();
        let mut next=b.clone();next.task_id="standing_neutral".into();next.task_generation+=1;
        let mut wrong=next.clone();wrong.control_epoch+=1;
        assert!(g.transition(&b,wrong,102).is_err());
        assert_eq!(g.state(),State::ActiveMotion);
        g.transition(&b,next.clone(),103).unwrap();
        assert_eq!(g.state(),State::Ready);assert_eq!(g.cycle(104),CycleOutput::Waiting);
        assert!(g.transition(&b,next.clone(),105).is_err());
        let mut p=fresh_permit(&next,106);p.operator_expires_ns=150;
        g.update_permit(p,106).unwrap();
        let mut t=fresh_target(&next,107);t.deadlines.operator_expires_ns=150;
        g.submit(t.clone(),107).unwrap();g.report_publish(2,true,t.native_target,108).unwrap();
        assert_eq!(g.cycle(109),CycleOutput::Waiting);assert_eq!(g.highest_control_epoch(),b.control_epoch);
    }
    #[test]
    fn mode_transition_requires_a_fresh_human_permit_and_preserves_target_order() {
        let (mut gate, motion) = active(Mode::Motion);
        gate.report_publish(1, true, [0.; 22], 101).unwrap();
        let mut human = binding(Mode::HumanH1);
        human.task_id = "human_h1".into();
        human.task_generation += 1;
        assert!(gate.transition_mode(&motion, human.clone(), qualification(Mode::Motion), 102).is_err());
        assert_eq!(gate.state(), State::ActiveMotion);
        gate.transition_mode(&motion, human.clone(), qualification(Mode::HumanH1), 103).unwrap();
        assert_eq!(gate.cycle(104), CycleOutput::Waiting);
        assert!(gate.submit(fresh_target(&human, 105), 105).is_err());
        gate.update_permit(fresh_permit(&human, 106), 106).unwrap();
        let mut next = fresh_target(&human, 107);
        next.deadlines.operator_expires_ns = 156;
        gate.submit(next.clone(), 107).unwrap();
        assert_eq!(gate.publication_deadline_ns(), Some(1000));
        gate.report_publish(2, true, next.native_target, 108).unwrap();
        assert_eq!(gate.state(), State::ActiveHuman);
        let mut standing = motion;
        standing.task_id = "standing_neutral".into();
        standing.task_generation = 3;
        gate.transition_mode(&human, standing, qualification(Mode::Motion), 109).unwrap();
        assert_eq!(gate.cycle(110), CycleOutput::Waiting);
        assert_eq!(gate.cycle(139),CycleOutput::Waiting);
        gate.fence(140);
        assert!(matches!(gate.cycle(141),CycleOutput::ProtectiveExit{..}));
    }
    fn binding(mode: Mode) -> Binding {
        Binding {
            robot_id: "q1".into(),
            hardware_profile: "hw-sha".into(),
            model_package: "model-sha".into(),
            runtime_session: "boot-1".into(),
            control_epoch: 1,
            task_id: "task-1".into(),
            task_generation: 1,
            model_generation: 1,
            mode,
            source: if mode == Mode::HumanH1 {
                Some(SourceBinding {
                    input_profile: edge_core::mocap_v2::PROFILE.into(),
                    source_id: "pico".into(),
                    device_id: "hmd".into(),
                    stream_id: "stream-1".into(),
                    calibration_id: "cal-1".into(),
                    calibration_hash: "cal-sha".into(),
                    calibration_epoch: 1,
                    kind: SourceKind::Native,
                })
            } else {
                None
            },
        }
    }
    fn qualification(mode: Mode) -> Qualification {
        Qualification {
            robot_id: "q1".into(),
            hardware_profile: "hw-sha".into(),
            model_package: "model-sha".into(),
            mode,
            validation_id: "test-only-not-hardware-evidence".into(),
            stop_profile: "test-only-stop".into(),
            valid_until_ns: 1000,
            max_target_age_ns: 30,
            max_observation_age_ns: 40,
            max_source_age_ns: 40,
            max_operator_lease_ns: 60,
            protective_exit_ns: 20,
            lower: [-1.; 22],
            upper: [1.; 22],
            max_command_delta: [0.; 22],
        }
    }
    fn permit(b: &Binding) -> RuntimePermit {
        RuntimePermit {
            binding: b.clone(),
            issued_at_ns: 100,
            operator_expires_ns: 150,
            operator_authorized: true,
            observation_sequence: 1,
            observed_at_ns: 95,
            observation_valid: true,
            clock_mapping_verified: true,
            human: b.source.as_ref().map(|s| HumanPermit {
                source: s.clone(),
                sample_sequence: 1,
                oldest_sample_at_ns: 95,
                all_five_valid: true,
                deadman_pressed: true,
            }),
        }
    }
    fn target(b: &Binding) -> Target {
        Target {
                        version: VERSION,
            binding: b.clone(),
            sequence: 1,
            observation_sequence: 1,
            source_sequence: b.source.as_ref().map(|_| 1),
            deadlines: Deadlines {
                generated_at_ns: 100,
                target_expires_ns: 125,
                observation_expires_ns: 130,
                operator_expires_ns: 150,
                source_expires_ns: b.source.as_ref().map(|_| 130),
            },
            native_target: [0.; 22],
            policy_action: [0.; 29],
            moving: false,
        }
    }
    fn active(mode: Mode) -> (RuntimeGate, Binding) {
        let b = binding(mode);
        let mut g = RuntimeGate::new("boot-1").unwrap();
        g.prepare(b.clone(), qualification(mode), 100).unwrap();
        g.update_permit(permit(&b), 100).unwrap();
        assert_eq!(
            g.submit(target(&b), 100).unwrap().stage,
            ReceiptStage::Accepted
        );
        (g, b)
    }
    fn fresh_permit(b: &Binding, now: u64) -> RuntimePermit {
        let mut p = permit(b);
        p.issued_at_ns = now;
        p.operator_expires_ns = now + 50;
        p.observation_sequence = 2;
        p.observed_at_ns = now;
        if let Some(h) = p.human.as_mut() {
            h.sample_sequence = 2;
            h.oldest_sample_at_ns = now;
        }
        p
    }
    fn fresh_target(b: &Binding, now: u64) -> Target {
        let mut t = target(b);
        t.sequence = 2;
        t.observation_sequence = 2;
        t.source_sequence = b.source.as_ref().map(|_| 2);
        t.deadlines = Deadlines {
            generated_at_ns: now,
            target_expires_ns: now + 25,
            observation_expires_ns: now + 30,
            operator_expires_ns: now + 50,
            source_expires_ns: b.source.as_ref().map(|_| now + 30),
        };
        t
    }
    #[test]
    fn sequential_inference_uses_sampling_time_instead_of_aging_the_input_during_compute() {
        let b = binding(Mode::Motion);
        let mut q = qualification(b.mode);
        q.max_operator_lease_ns = 300;
        let mut g = RuntimeGate::new("boot-1").unwrap();
        g.prepare(b.clone(),q.clone(),100).unwrap();
        let mut p = permit(&b); p.operator_expires_ns=300;
        g.update_permit(p,100).unwrap();
        // Input observed at 95 was fresh when sampled. Its age at 210 is a
        // performance measurement, not a publication or task expiry.
        assert_eq!(g.cycle(210),CycleOutput::Waiting);
        let mut t=target(&b);
        t.deadlines=Deadlines{generated_at_ns:210,target_expires_ns:235,
            observation_expires_ns:300,operator_expires_ns:300,source_expires_ns:None};
        g.submit(t.clone(),210).unwrap();
        assert_eq!(g.publication_deadline_ns(),Some(1000));
        g.report_publish(1,true,t.native_target,211).unwrap();
        assert_eq!(g.cycle(250),CycleOutput::Waiting);
        assert!(g.submit(t,251).is_err(),"a duplicate output cannot be sent again");
        assert_eq!(g.cycle(300), CycleOutput::Waiting);
        g.fence(301);
        assert!(matches!(g.cycle(302), CycleOutput::ProtectiveExit{..}));
        let mut stale = RuntimeGate::new("boot-1").unwrap();
        stale.prepare(b.clone(),q,100).unwrap();
        let mut p=permit(&b);p.issued_at_ns=150;p.operator_expires_ns=300;
        assert!(stale.update_permit(p,150).is_err(),"new observations still originate from live feedback");
    }
    #[test]
    fn consumed_target_expiry_does_not_interrupt_inference_on_newer_live_inputs() {
        let (mut g, b) = active(Mode::HumanH1);
        g.report_publish(1, true, target(&b).native_target, 101).unwrap();
        g.update_permit(fresh_permit(&b, 120), 120).unwrap();
        // Target 1 expired at 125; current input permit remains live. Nothing is
        // republished while target 2 is being calculated.
        assert_eq!(g.cycle(130), CycleOutput::Waiting);
        assert_eq!(g.state(), State::ActiveHuman);
        let mut next = fresh_target(&b, 130);
        next.deadlines.operator_expires_ns = 170;
        assert!(g.submit(next.clone(), 130).is_ok());
        assert!(matches!(g.cycle(131), CycleOutput::Command(_)));
        g.report_publish(2, true, next.native_target, 131).unwrap();
        assert_eq!(g.cycle(156), CycleOutput::Waiting);
        assert_eq!(g.cycle(170),CycleOutput::Waiting);
        g.fence(171);
        assert!(matches!(g.cycle(172),CycleOutput::ProtectiveExit{..}));
    }
    #[test]
    fn pc_receive_time_h1_can_publish_after_the_old_source_deadline() {
        let mut b = binding(Mode::HumanH1);
        b.source.as_mut().unwrap().input_profile = edge_core::mocap_v2::PROFILE_PC_RECEIVE_TIME.into();
        let mut gate = RuntimeGate::new("boot-1").unwrap();
        gate.prepare(b.clone(), qualification(b.mode), 100).unwrap();
        gate.update_permit(permit(&b), 100).unwrap();
        let mut t = target(&b);
        // The former source deadline was 95 + 40. Inference completes after it.
        t.deadlines = Deadlines {
            generated_at_ns: 138,
            target_expires_ns: 160,
            observation_expires_ns: 150,
            operator_expires_ns: 150,
            source_expires_ns: None,
        };
        assert_eq!(gate.submit(t.clone(), 138).unwrap().stage, ReceiptStage::Accepted);
        assert_eq!(gate.publication_deadline_ns(), Some(1000));
        assert!(matches!(gate.cycle(139), CycleOutput::Command(_)));
        gate.report_publish(1, true, t.native_target, 139).unwrap();
        assert_eq!(gate.cycle(149), CycleOutput::Waiting);
        assert_eq!(gate.cycle(150), CycleOutput::Waiting);
        gate.fence(151);
        assert!(matches!(gate.cycle(152), CycleOutput::ProtectiveExit { .. }));
    }

    #[test]
    fn sequential_slow_frame_survives_old_deadlines_and_explicit_stop_still_fences() {
        let binding = binding(Mode::Motion);
        let mut gate = RuntimeGate::new("boot-1").unwrap();
        gate.prepare(binding.clone(), qualification(binding.mode), 100).unwrap();
        gate.update_permit(permit(&binding), 100).unwrap();
        // The original target and operator expiries were 125 and 150.
        assert_eq!(gate.cycle(700), CycleOutput::Waiting);
        let target = target(&binding);
        gate.submit(target.clone(), 700).unwrap();
        assert_eq!(gate.publication_deadline_ns(), Some(1000));
        gate.report_publish(1, true, target.native_target, 780).unwrap();
        assert_eq!(gate.cycle(800), CycleOutput::Waiting);
        gate.fence(810);
        assert!(matches!(gate.cycle(811), CycleOutput::ProtectiveExit { .. }));
        gate.complete_stop(812, true).unwrap();
        assert_eq!(gate.state(), State::Disarmed);
    }

    #[test]
    fn consumed_target_allows_a_new_sample_after_old_permit_metadata_expires() {
        let(mut g,b)=active(Mode::Motion);
        g.report_publish(1,true,target(&b).native_target,101).unwrap();
        g.update_permit(fresh_permit(&b,151),151).unwrap();
        assert_eq!(g.state(),State::ActiveMotion);
        assert_eq!(g.cycle(152),CycleOutput::Waiting);
    }
    #[test]
    fn slow_frame_can_be_followed_by_new_input_but_stopped_epoch_cannot_revive() {
        let(mut g,b)=active(Mode::HumanH1);
        g.update_permit(fresh_permit(&b,130),130).unwrap();
        g.submit(fresh_target(&b,130),130).unwrap();
        assert!(matches!(g.cycle(131),CycleOutput::Command(_)));
        g.fence(132);assert!(g.submit(fresh_target(&b,133),133).is_err());
        g.complete_stop(134,true).unwrap();
        assert!(g.prepare(b.clone(),qualification(b.mode),135).is_err());
        let mut next=b;next.control_epoch+=1;
        g.prepare(next.clone(),qualification(next.mode),136).unwrap();
    }
    #[test]
    fn outstanding_target_frame_expiry_does_not_reject_the_next_target() {
        let(mut g,b)=active(Mode::HumanH1);
        g.update_permit(fresh_permit(&b,120),120).unwrap();
        let mut t=fresh_target(&b,130);t.deadlines.observation_expires_ns=150;
        t.deadlines.source_expires_ns=Some(150);t.deadlines.operator_expires_ns=170;
        g.submit(t,130).unwrap();assert_eq!(g.state(),State::ActiveHuman);
    }
    #[test]
    fn frame_metadata_does_not_expire_ready_permits_but_task_qualification_does() {
        for expired_condition in 0..4 {
            let b = binding(Mode::HumanH1);
            let mut q = qualification(b.mode);
            let mut old = permit(&b);
            match expired_condition {
                0 => old.operator_expires_ns = 110,
                1 => q.max_observation_age_ns = 15,
                2 => q.max_source_age_ns = 15,
                _ => q.valid_until_ns = 110,
            }
            let mut g = RuntimeGate::new("boot-1").unwrap();
            g.prepare(b.clone(), q, 100).unwrap();
            g.update_permit(old, 100).unwrap();
            // No target or cycle: a Ready episode's previous permit also expires.
            let result=g.update_permit(fresh_permit(&b,110),110);
            assert_eq!(result.is_err(),expired_condition==3);
            assert_eq!(g.state(),if expired_condition==3 {State::Stopping}else{State::Ready});
        }
    }
    #[test]
    fn stationary_human_keeps_running_until_explicit_fence() {
        let (mut g, b) = active(Mode::HumanH1);
        let mut p = permit(&b);
        p.issued_at_ns = 105;
        p.operator_expires_ns = 110;
        g.update_permit(p, 105).unwrap();
        assert!(matches!(g.cycle(109), CycleOutput::Command(_)));
        g.report_publish(1,true,target(&b).native_target,109).unwrap();
        assert_eq!(g.cycle(110),CycleOutput::Waiting);
        g.fence(111);assert_eq!(g.state(),State::Stopping);
    }
    #[test]
    fn legacy_frame_expiry_metadata_cannot_stop_sequential_execution() {
        for field in 0..4 {
            let b = binding(Mode::HumanH1);
            let mut g = RuntimeGate::new("boot-1").unwrap();
            g.prepare(b.clone(), qualification(b.mode), 100).unwrap();
            g.update_permit(permit(&b), 100).unwrap();
            let mut t = target(&b);
            match field {
                0 => t.deadlines.target_expires_ns = 110,
                1 => t.deadlines.observation_expires_ns = 110,
                2 => t.deadlines.operator_expires_ns = 110,
                _ => t.deadlines.source_expires_ns = Some(110),
            };
            g.submit(t, 100).unwrap();
            assert!(matches!(g.cycle(110),CycleOutput::Command(_)));
        }
    }
    #[test]
    fn replay_and_missing_qualification_cannot_prepare() {
        let mut g = RuntimeGate::new("boot-1").unwrap();
        let mut b = binding(Mode::HumanH1);
        b.source.as_mut().unwrap().kind = SourceKind::Replay;
        assert!(g.prepare(b, qualification(Mode::HumanH1), 100).is_err());
        let mut q = qualification(Mode::Motion);
        q.validation_id.clear();
        assert!(g.prepare(binding(Mode::Motion), q, 100).is_err());
        assert_eq!(g.state(), State::Disarmed);
    }
    #[test]
    fn runtime_allocates_epochs_across_clients_without_preemption() {
        let mut gate=RuntimeGate::new("boot-1").unwrap();
        let mut first=binding(Mode::Motion);first.control_epoch=900;
        gate.prepare(first.clone(),qualification(Mode::Motion),100).unwrap();
        assert_eq!(gate.prepare_next(binding(Mode::Motion),qualification(Mode::Motion),101).unwrap_err(),"runtime_not_disarmed");
        assert_eq!(gate.highest_control_epoch(),900);
        gate.fence(102);gate.complete_stop(103,true).unwrap();
        let allocated=gate.prepare_next(binding(Mode::Motion),qualification(Mode::Motion),104).unwrap();
        assert_eq!(allocated.control_epoch,901);
        assert_eq!(gate.highest_control_epoch(),901);
        gate.fence(105);gate.complete_stop(106,true).unwrap();
        let mut wrong=binding(Mode::Motion);wrong.runtime_session="different-boot".into();
        assert!(gate.prepare_next(wrong,qualification(Mode::Motion),107).is_err());
        assert_eq!(gate.highest_control_epoch(),901,"failed validation never consumes an epoch");
        let mut invalid=qualification(Mode::Motion);invalid.validation_id.clear();
        assert!(gate.prepare_next(binding(Mode::Motion),invalid,108).is_err());
        assert_eq!(gate.highest_control_epoch(),901);
        assert_eq!(gate.prepare_next(binding(Mode::Motion),qualification(Mode::Motion),109).unwrap().control_epoch,902);
        gate.fence(110);gate.complete_stop(111,true).unwrap();
        gate.highest_control_epoch=u64::MAX;
        assert_eq!(gate.prepare_next(binding(Mode::Motion),qualification(Mode::Motion),112).unwrap_err(),"execution_epoch_exhausted");
    }
    #[test]
    fn fence_requires_measured_stop_then_new_control_epoch() {
        let (mut g, b) = active(Mode::HumanH1);
        g.fence(105);
        assert!(g.submit(target(&b), 106).is_err());
        assert!(g.complete_stop(107, false).is_err());
        g.complete_stop(108, true).unwrap();
        assert!(g.prepare(b.clone(), qualification(b.mode), 109).is_err());
        let mut next = b.clone();
        next.control_epoch += 1;
        g.prepare(next.clone(), qualification(next.mode), 109)
            .unwrap();
        assert!(matches!(g.cycle(109), CycleOutput::Waiting));
        assert!(g.submit(target(&b), 109).is_err());
    }
    #[test]
    fn frozen_sources_and_duplicate_targets_cannot_advance_execution() {
        let (mut g, b) = active(Mode::HumanH1);
        assert!(g.submit(target(&b), 101).is_err());
        let mut t = target(&b);
        t.sequence = 2;
        t.observation_sequence = 2;
        let mut p = permit(&b);
        p.issued_at_ns = 102;
        p.observation_sequence = 2;
        g.update_permit(p, 102).unwrap();
        assert!(g.submit(t, 102).is_err());
    }
    #[test]
    fn stop_deadline_and_clock_regression_disarm_cleanly_without_permanent_lockout() {
        let (mut g, b) = active(Mode::Motion);
        g.fence(101);
        assert_eq!(g.cycle(121), CycleOutput::Disarmed);
        assert_eq!(g.state(), State::Disarmed);
        assert_eq!(g.reason(), "stop_window_elapsed");
        let mut next = b.clone();
        next.control_epoch += 1;
        assert!(g.prepare(next, qualification(Mode::Motion), 122).is_ok());

        let (mut other, _) = active(Mode::Motion);
        assert_eq!(other.cycle(99), CycleOutput::Disarmed);
        assert_eq!(other.state(), State::Disarmed);
        assert_eq!(other.reason(), "runtime_clock_regression");
    }
    #[test]
    fn joint_limits_and_nonfinite_targets_are_rejected() {
        for bad in [f32::NAN, f32::INFINITY, 1.1] {
            let (mut g, b) = active(Mode::Motion);
            let mut p = permit(&b);
            p.issued_at_ns = 101;
            p.observation_sequence = 2;
            g.update_permit(p, 101).unwrap();
            let mut t = target(&b);
            t.sequence = 2;
            t.observation_sequence = 2;
            t.native_target[3] = bad;
            assert!(g.submit(t, 101).is_err());
        }
    }

    #[test]
    fn wrong_generation_or_source_calibration_never_replaces_current_target() {
        let (mut g, b) = active(Mode::HumanH1);
        let mut late = target(&b);
        late.sequence = 2;
        late.binding.model_generation += 1;
        assert!(g.submit(late, 101).is_err());
        let mut changed = target(&b);
        changed.sequence = 2;
        changed.binding.source.as_mut().unwrap().calibration_epoch += 1;
        assert!(g.submit(changed, 102).is_err());
        match g.cycle(103) {
            CycleOutput::Command(t) => assert_eq!(t.sequence, 1),
            other => panic!("unexpected {other:?}"),
        };
    }
    #[test]
    fn sdk_receipt_does_not_claim_device_acknowledgement() {
        let (mut g, _) = active(Mode::Motion);
        let r = g.report_publish(1, true, [0.; 22], 101).unwrap();
        assert_eq!(r.stage, ReceiptStage::SdkPublished);
        assert_eq!(r.commanded_native, Some([0.; 22]));
    }
    #[test]
    fn current_permit_keeps_pending_target_independent_of_frame_expiry() {
        let (mut g, b) = active(Mode::HumanH1);
        let mut p = permit(&b);
        p.issued_at_ns = 120;
        p.observed_at_ns = 119;
        p.observation_sequence = 2;
        let h = p.human.as_mut().unwrap();
        h.sample_sequence = 2;
        h.oldest_sample_at_ns = 119;
        g.update_permit(p, 120).unwrap();
        assert!(matches!(g.cycle(125),CycleOutput::Command(_)));
    }
    #[test]
    fn released_deadman_revokes_issued_target_without_waiting_for_ttl() {
        let (mut g, b) = active(Mode::HumanH1);
        let mut p = permit(&b);
        p.issued_at_ns = 101;
        p.human.as_mut().unwrap().deadman_pressed = false;
        assert!(g.update_permit(p, 101).is_err());
        assert!(matches!(g.cycle(101), CycleOutput::ProtectiveExit { .. }));
    }
    #[test]
    fn failed_or_modified_sdk_publication_retires_episode() {
        let (mut g, _) = active(Mode::Motion);
        assert!(g.report_publish(1, false, [0.; 22], 101).is_err());
        assert_eq!(g.state(), State::Stopping);
        let (mut g, _) = active(Mode::Motion);
        let mut q = [0.; 22];
        q[0] = 0.01;
        assert!(g.report_publish(1, true, q, 101).is_err());
        assert_eq!(g.state(), State::Stopping);
    }
}
