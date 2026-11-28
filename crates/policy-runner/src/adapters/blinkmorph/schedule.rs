//! Fixed-period episode ledger. Only an authenticated SDK publication commits history.
use edge_core::execution::{Receipt, ReceiptStage, Target};
const PERIOD_NS: u64 = 20_000_000;
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Ticket {
    pub generation: u64,
    pub sequence: u64,
    pub observation: u64,
    pub started_ns: u64,
}
pub struct Episode {
    generation: u64,
    next_ns: Option<u64>,
    sequence: u64,
    last_observation: u64,
    last_now: u64,
    pending: Option<Ticket>,
    previous: [f32; 29],
    last_published_native: Option<[f32; 22]>,
    failed: bool,
}
impl Episode {
    pub fn new(generation: u64) -> Result<Self, String> {
        if generation == 0 {
            return Err("invalid_episode_generation".into());
        }
        Ok(Self {
            generation,
            next_ns: None,
            sequence: 0,
            last_observation: 0,
            last_now: 0,
            pending: None,
            previous: [0.; 29],
            last_published_native: None,
            failed: false,
        })
    }
    pub fn previous(&self) -> [f32; 29] {
        self.previous
    }
    pub fn last_published_native(&self) -> Option<[f32; 22]> {
        self.last_published_native
    }
    pub fn last_observation(&self) -> u64 {
        self.last_observation
    }
    pub fn due(&self, now: u64) -> bool {
        self.next_ns.is_none_or(|t| now >= t)
    }
    /// Wait for a newly sampled input without advancing target or action history.
    pub fn wait_for_input(&mut self, now: u64) {
        self.next_ns = Some(now.saturating_add(2_000_000));
    }
    fn fail<T>(&mut self, reason: &str) -> Result<T, String> {
        self.failed = true;
        self.pending = None;
        Err(reason.into())
    }
    pub fn begin(&mut self, now: u64, observation: u64) -> Result<Ticket, String> {
        if self.failed {
            return Err("episode_retired".into());
        }
        if now < self.last_now {
            return self.fail("scheduler_clock_regression");
        }
        self.last_now = now;
        if self.pending.is_some() {
            return self.fail("inference_or_publication_pending");
        }
        if let Some(next) = self.next_ns {
            if now < next {
                return Err("tick_not_due".into());
            }
        }
        if observation == 0 || observation <= self.last_observation {
            return self.fail("robot_observation_repeated_or_reordered");
        }
        self.last_observation = observation;
        self.sequence = self
            .sequence
            .checked_add(1)
            .ok_or("policy_sequence_overflow")?;
        let t = Ticket {
            generation: self.generation,
            sequence: self.sequence,
            observation,
            started_ns: now,
        };
        self.next_ns = Some(now.checked_add(PERIOD_NS).ok_or("policy_clock_overflow")?);
        self.pending = Some(t.clone());
        Ok(t)
    }
    pub fn finish(
        &mut self,
        ticket: &Ticket,
        target: &Target,
        receipt: &Receipt,
        now: u64,
        missing: &[bool; 29],
        applied_action: Option<[f32; 29]>,
    ) -> Result<(), String> {
        if self.failed {
            return Err("episode_retired".into());
        }
        if self.pending.as_ref() != Some(ticket)
            || ticket.generation != self.generation
            || now < self.last_now
        {
            return self.fail("inference_ticket_retired_or_clock_regressed");
        }
        self.last_now = now;
        if receipt.stage != ReceiptStage::SdkPublished
            || receipt.version != 3
            || receipt.binding != target.binding
            || receipt.sequence != target.sequence
            || target.sequence != ticket.sequence
            || target.observation_sequence != ticket.observation
        {
            return self.fail("publication_receipt_mismatch");
        }
        let Some(commanded) = receipt.commanded_native else {
            return self.fail("publication_values_missing");
        };
        if commanded.iter().any(|a| !a.is_finite())
            || target.policy_action.iter().any(|x| !x.is_finite())
            || applied_action.is_some_and(|action| action.iter().any(|x| !x.is_finite()))
        {
            return self.fail("publication_diverged");
        }
        self.previous = applied_action.unwrap_or(target.policy_action);
        self.last_published_native = Some(commanded);
        for (i, is_missing) in missing.iter().enumerate() {
            if *is_missing {
                self.previous[i] = 0.;
            }
        }
        self.pending = None;
        Ok(())
    }
    pub fn retire(&mut self) {
        self.failed = true;
        self.pending = None;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use edge_core::execution::*;
    fn target(seq: u64) -> Target {
        Target {
            version: 3,
            binding: Binding {
                robot_id: "q1".into(),
                hardware_profile: "test".into(),
                model_package: "test".into(),
                runtime_session: "boot".into(),
                control_epoch: 1,
                task_id: "test".into(),
                task_generation: 1,
                model_generation: 1,
                mode: Mode::Motion,
                source: None,
            },
            sequence: seq,
            observation_sequence: seq,
            source_sequence: None,
            deadlines: Deadlines {
                generated_at_ns: 100,
                target_expires_ns: 100_000_000,
                observation_expires_ns: 100_000_000,
                operator_expires_ns: 100_000_000,
                source_expires_ns: None,
            },
            native_target: [0.; 22],
            policy_action: [2.; 29],
            moving: false,
        }
    }
    #[test]
    fn supported_slow_inference_logs_timing_without_retiring_the_serial_episode() {
        let mut e = Episode::new(1).unwrap();
        let k = e.begin(100, 1).unwrap();
        let mut t = target(1);
        t.deadlines.target_expires_ns = 300_000_000;
        let r = Receipt {
            version: 3,
            binding: t.binding.clone(),
            sequence: 1,
            stage: ReceiptStage::SdkPublished,
            at_ns: 150_000_000,
            commanded_native: Some([0.; 22]),
        };
        assert!(150_000_001 - k.started_ns > PERIOD_NS);
        e.finish(&k, &t, &r, 150_000_001, &[false; 29], None)
            .unwrap();
        assert_eq!(e.previous(), [2.; 29]);
        assert_eq!(e.begin(150_000_002, 2).unwrap().sequence, 2);
    }
    #[test]
    fn supported_tick_overrun_rebases_without_retiring_or_repeating_targets() {
        let mut e = Episode::new(1).unwrap();
        let k = e.begin(100, 1).unwrap();
        let t = target(1);
        let r = Receipt {
            version: 3,
            binding: t.binding.clone(),
            sequence: 1,
            stage: ReceiptStage::SdkPublished,
            at_ns: 101,
            commanded_native: Some([0.; 22]),
        };
        e.finish(&k, &t, &r, 90_000_000, &[false; 29], None)
            .unwrap();
        let second = e.begin(90_000_001, 2).unwrap();
        assert_eq!(second.sequence, 2);
        assert!(!e.due(90_000_002));
        assert!(e.due(110_000_001));
        assert_eq!(e.previous(), [2.; 29]);
    }
    #[test]
    fn only_published_action_commits_and_missing_slots_stay_zero() {
        let mut e = Episode::new(1).unwrap();
        let k = e.begin(100, 1).unwrap();
        assert_eq!(e.previous(), [0.; 29]);
        let t = target(1);
        let r = Receipt {
            version: 3,
            binding: t.binding.clone(),
            sequence: 1,
            stage: ReceiptStage::SdkPublished,
            at_ns: 101,
            commanded_native: Some([0.; 22]),
        };
        let mut missing = [false; 29];
        missing[14] = true;
        e.finish(&k, &t, &r, 102, &missing, None).unwrap();
        assert_eq!(e.previous()[0], 2.);
        assert_eq!(e.previous()[14], 0.);
        assert!(e.begin(20_000_100, 2).is_ok());
    }
    #[test]
    fn feedback_can_use_the_applied_command_without_changing_the_raw_action() {
        let mut episode = Episode::new(1).unwrap();
        let ticket = episode.begin(100, 1).unwrap();
        let target = target(1);
        let receipt = Receipt {
            version: 3,
            binding: target.binding.clone(),
            sequence: 1,
            stage: ReceiptStage::SdkPublished,
            at_ns: 101,
            commanded_native: Some([0.1; 22]),
        };
        let mut missing = [false; 29];
        missing[14] = true;
        episode
            .finish(&ticket, &target, &receipt, 102, &missing, Some([0.4; 29]))
            .unwrap();
        assert_eq!(target.policy_action, [2.; 29]);
        assert_eq!(episode.previous()[0], 0.4);
        assert_eq!(episode.previous()[14], 0.);
    }
    #[test]
    fn slow_result_and_delayed_cycle_preserve_the_episode_and_raw_action_history() {
        let mut e = Episode::new(1).unwrap();
        let ticket = e.begin(100, 1).unwrap();
        let t = target(1);
        let r = Receipt {
            version: 3,
            binding: t.binding.clone(),
            sequence: 1,
            stage: ReceiptStage::SdkPublished,
            at_ns: 500_000_000,
            commanded_native: Some([0.; 22]),
        };
        e.finish(&ticket, &t, &r, 500_000_001, &[false; 29], None)
            .unwrap();
        assert_eq!(e.previous(), [2.; 29]);
        assert_eq!(e.begin(500_000_002, 2).unwrap().sequence, 2);
    }
    #[test]
    fn accepted_receipt_cannot_advance_history() {
        let mut e = Episode::new(1).unwrap();
        let k = e.begin(10, 1).unwrap();
        let t = target(1);
        let r = Receipt {
            version: 3,
            binding: t.binding.clone(),
            sequence: 1,
            stage: ReceiptStage::Accepted,
            at_ns: 11,
            commanded_native: None,
        };
        assert!(e.finish(&k, &t, &r, 12, &[false; 29], None).is_err());
        assert_eq!(e.previous(), [0.; 29]);
    }
    #[test]
    fn delayed_tick_never_produces_catch_up_burst() {
        let mut e = Episode::new(1).unwrap();
        let k = e.begin(100, 1).unwrap();
        let t = target(1);
        let r = Receipt {
            version: 3,
            binding: t.binding.clone(),
            sequence: 1,
            stage: ReceiptStage::SdkPublished,
            at_ns: 101,
            commanded_native: Some([0.; 22]),
        };
        e.finish(&k, &t, &r, 101, &[false; 29], None).unwrap();
        let k = e.begin(39_000_100, 2).unwrap();
        let mut t = target(2);
        t.deadlines.generated_at_ns = 39_000_100;
        let r = Receipt {
            version: 3,
            binding: t.binding.clone(),
            sequence: 2,
            stage: ReceiptStage::SdkPublished,
            at_ns: 39_000_101,
            commanded_native: Some([0.; 22]),
        };
        e.finish(&k, &t, &r, 39_000_101, &[false; 29], None)
            .unwrap();
        assert!(!e.due(40_000_100));
        assert!(e.due(59_000_100));
    }
}
#[test]
fn waiting_for_a_new_input_does_not_issue_a_ticket() {
    let mut episode = Episode::new(1).unwrap();
    episode.wait_for_input(100);
    assert!(!episode.due(2_000_099));
    assert!(episode.due(2_000_100));
    let ticket = episode.begin(2_000_100, 1).unwrap();
    assert_eq!(ticket.sequence, 1);
    assert_eq!(episode.previous(), [0.; 29]);
}
