/// Process-local operator lease. This is not a device watchdog or an authentication token.
#[derive(Clone, Debug)]
pub struct OperatorLease {
    timeout: f64,
    owner: Option<String>,
    sequence: Option<u64>,
    at: f64,
}
impl OperatorLease {
    pub fn new(timeout: f64) -> Result<Self, String> {
        if !timeout.is_finite() || timeout <= 0.0 {
            return Err("invalid lease timeout".into());
        }
        Ok(Self {
            timeout,
            owner: None,
            sequence: None,
            at: 0.0,
        })
    }
    pub fn renew(&mut self, client: &str, sequence: u64, now: f64) -> Result<(), String> {
        if client.is_empty() || client.len() >= 100 {
            return Err("invalid client_id".into());
        }
        if !now.is_finite() || now < self.at {
            return Err("invalid or regressed lease clock".into());
        }
        let same = self.owner.as_deref() == Some(client);
        if !same && self.owner.is_some() && now < self.at + self.timeout {
            return Err("另一操作者正在控制".into());
        }
        if same && self.sequence.is_some_and(|old| sequence <= old) {
            return Err("心跳序号过期".into());
        }
        self.owner = Some(client.into());
        self.sequence = Some(sequence);
        self.at = now;
        Ok(())
    }
    pub fn owns(&self, client: &str, now: f64) -> bool {
        self.active(now) && self.owner.as_deref() == Some(client)
    }
    pub fn active(&self, now: f64) -> bool {
        self.owner.is_some() && now.is_finite() && now >= self.at && now <= self.at + self.timeout
    }
    pub fn last_input_at(&self) -> f64 {
        self.at
    }
}
