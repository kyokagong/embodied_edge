use crate::runtime::events::{Priority, QueueMessage};
use serde_json::{json, Value};
use std::collections::{BinaryHeap, VecDeque};
use std::sync::atomic::{AtomicU64, Ordering as AtomicOrdering};
use tokio::sync::{watch, Mutex, Notify};

/// MessageQueue is the single priority event entrance for AgentLoop;
/// TaskQueue buffers independent queued tasks in FIFO order.
/// `run_epoch` + `epoch_tx` provide deterministic hard-preemption across
/// in-flight LLM requests, spawned tools, and queued messages.
pub struct DualQueueBus {
    seq: AtomicU64,
    run_epoch: AtomicU64,
    epoch_tx: watch::Sender<u64>,
    msg_heap: Mutex<BinaryHeap<QueueMessage>>,
    msg_notify: Notify,
    task_fifo: Mutex<VecDeque<Value>>,
}

impl Default for DualQueueBus {
    fn default() -> Self {
        Self::new()
    }
}

impl DualQueueBus {
    pub fn new() -> Self {
        let (epoch_tx, _) = watch::channel(0u64);
        Self {
            seq: AtomicU64::new(0),
            run_epoch: AtomicU64::new(0),
            epoch_tx,
            msg_heap: Mutex::new(BinaryHeap::new()),
            msg_notify: Notify::new(),
            task_fifo: Mutex::new(VecDeque::new()),
        }
    }

    pub fn current_epoch(&self) -> u64 {
        self.run_epoch.load(AtomicOrdering::SeqCst)
    }

    pub fn subscribe_epoch(&self) -> watch::Receiver<u64> {
        self.epoch_tx.subscribe()
    }

    pub async fn push_message(
        &self,
        priority: Priority,
        kind: &str,
        payload: Value,
        task_id: Option<String>,
    ) {
        let epoch = self.current_epoch();
        self.push_message_with_epoch(priority, epoch, kind, payload, task_id)
            .await;
    }

    pub async fn push_message_if_epoch(
        &self,
        priority: Priority,
        expected_epoch: u64,
        kind: &str,
        payload: Value,
        task_id: Option<String>,
    ) -> bool {
        if self.current_epoch() != expected_epoch {
            return false;
        }
        let mut heap = self.msg_heap.lock().await;
        if self.current_epoch() != expected_epoch {
            return false;
        }
        let seq = self.seq.fetch_add(1, AtomicOrdering::Relaxed);
        heap.push(QueueMessage {
            priority,
            seq,
            epoch: expected_epoch,
            kind: kind.to_string(),
            payload,
            task_id,
        });
        drop(heap);
        self.msg_notify.notify_one();
        true
    }

    async fn push_message_with_epoch(
        &self,
        priority: Priority,
        epoch: u64,
        kind: &str,
        payload: Value,
        task_id: Option<String>,
    ) {
        let seq = self.seq.fetch_add(1, AtomicOrdering::Relaxed);
        self.msg_heap.lock().await.push(QueueMessage {
            priority,
            seq,
            epoch,
            kind: kind.to_string(),
            payload,
            task_id,
        });
        self.msg_notify.notify_one();
    }

    /// Atomically bump `run_epoch`, wake all `select!` cancellers, drain EVERY pending
    /// message and queued task, and enqueue a single P0 `interrupt` marker.
    pub async fn preempt_and_clear(&self, reason: &str, extra_payload: Value) -> u64 {
        let new_epoch = self.run_epoch.fetch_add(1, AtomicOrdering::SeqCst) + 1;
        let _ = self.epoch_tx.send(new_epoch);
        {
            let mut heap = self.msg_heap.lock().await;
            heap.clear();
            let seq = self.seq.fetch_add(1, AtomicOrdering::Relaxed);
            heap.push(QueueMessage {
                priority: Priority::P0SafetyInterrupt,
                seq,
                epoch: new_epoch,
                kind: "interrupt".to_string(),
                payload: json!({
                    "reason": reason,
                    "epoch": new_epoch,
                    "extra": extra_payload,
                }),
                task_id: None,
            });
        }
        self.task_fifo.lock().await.clear();
        self.msg_notify.notify_one();
        new_epoch
    }

    pub async fn pop_message(&self) -> QueueMessage {
        loop {
            if let Some(m) = self.msg_heap.lock().await.pop() {
                return m;
            }
            self.msg_notify.notified().await;
        }
    }

    pub async fn push_task(&self, task_spec: Value) {
        self.task_fifo.lock().await.push_back(task_spec);
    }

    pub async fn task_queue_snapshot(&self) -> Vec<Value> {
        self.task_fifo.lock().await.iter().cloned().collect()
    }

    pub async fn clear_tasks(&self) {
        self.task_fifo.lock().await.clear();
    }

    pub async fn dispatch_next_task_if_any(&self) -> bool {
        if let Some(task) = self.task_fifo.lock().await.pop_front() {
            let tid = task["task_id"].as_str().map(str::to_string);
            self.push_message(Priority::P3DispatchedTask, "task_start", task, tid)
                .await;
            return true;
        }
        false
    }
}
