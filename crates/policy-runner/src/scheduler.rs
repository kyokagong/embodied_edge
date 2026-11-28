use crate::adapters::blinkmimic::{
    model::Model,
    observation::{command_goal, Observation},
    package::Package,
    reference::Clip,
    task::TaskState,
};
use edge_core::compat::q1::rotation::{pelvis, yaw};
use edge_core::compat::q1::{
    flight::Recorder,
    hardware::Hardware,
    ipc::Socket,
    policy::PROTOCOL,
    types::{clock, BridgeStatus, Request, Target},
};
use serde_json::{json, Value};
use std::{
    collections::{BTreeMap, VecDeque},
    path::PathBuf,
    sync::{
        atomic::{AtomicBool, Ordering},
        Arc, Mutex,
    },
    thread,
    time::{Duration, Instant},
};
fn pose_raw(q: [f32; 22], home: [f32; 22], offset: [f32; 22]) -> [f32; 22] {
    std::array::from_fn(|i| ((q[i] - home[i] - offset[i]) / 0.25).clamp(-20., 20.))
}
fn model_target(raw: [f32; 22], home: [f32; 22], offset: [f32; 22], h: &Hardware) -> [f32; 22] {
    std::array::from_fn(|i| {
        (home[i] + 0.25 * raw[i].clamp(-20., 20.) + offset[i]).clamp(h.lower[i], h.upper[i])
    })
}
fn takeover_allowed(began: f64, now: f64, operator_at: f64) -> bool {
    [began, now, operator_at].iter().all(|v| v.is_finite())
        && (0. ..=0.25).contains(&(now - began))
        && (0. ..=0.6).contains(&(now - operator_at))
}
struct Job {
    id: u64,
    generation: u64,
    epoch: u64,
    observed: f64,
    history: [f32; 780],
    goal: [f32; 594],
    reference: [[f32; 3]; 3],
    context: Value,
}
struct Prediction {
    id: u64,
    generation: u64,
    epoch: u64,
    observed: f64,
    completed: f64,
    raw: [f32; 22],
    reference: [[f32; 3]; 3],
    ms: f64,
    context: Value,
}
pub struct Core {
    pub bridge: BridgeStatus,
    pub task: TaskState,
    pub enabled: bool,
    pub initializing: bool,
    pub takeover_began: f64,
    pub initial_sequence: Option<u64>,
    pub generation: u64,
    pub phase: String,
    pub fault: Option<String>,
    pub target: [f32; 22],
    pub raw: [f32; 22],
    pub input_count: u64,
    pub model_count: u64,
    pub inference_ms: f64,
    pub operator_at: f64,

    pub events: VecDeque<String>,
    pub parity: Value,
}
impl Core {
    pub fn event(&mut self, s: impl Into<String>) {
        if self.events.len() >= 40 {
            self.events.pop_front();
        }
        self.events.push_back(s.into());
    }
    pub fn fail(&mut self, s: impl Into<String>) {
        let s = s.into();
        self.event(s.clone());
        self.fault = Some(s);
        self.enabled = false;
        self.initializing = false;
        self.phase = "FAULT".into();
        self.generation += 1;
    }
}

pub fn start(
    core: Arc<Mutex<Core>>,
    hardware: Hardware,
    package: Arc<Package>,
    clips: Arc<BTreeMap<String, Clip>>,
    mut model: Model,
    socket: PathBuf,
    flight: Recorder<Value>,
    requests: Arc<Mutex<VecDeque<Request>>>,
    quit: Arc<AtomicBool>,
) -> Result<(), Box<dyn std::error::Error>> {
    let jobs: Arc<Mutex<Option<Job>>> = Arc::new(Mutex::new(None));
    let predictions: Arc<Mutex<Option<Prediction>>> = Arc::new(Mutex::new(None));
    let (jc, pc, mc, qc, log) = (
        jobs.clone(),
        predictions.clone(),
        core.clone(),
        quit.clone(),
        flight.clone(),
    );
    thread::Builder::new().name("q1-policy-onnx".into()).spawn(move||{
        let mut idle_logged=0.;
        while !qc.load(Ordering::Acquire){
            let job=jc.lock().unwrap().take();
            if let Some(job)=job {
                let started=clock();let record=mc.lock().unwrap().enabled||started-idle_logged>=1.;
                if record {idle_logged=started;log.record(json!({"kind":"input","id":job.id,"generation":job.generation,"epoch":job.epoch,"observed":job.observed,"history":job.history.as_slice(),"goal":job.goal.as_slice(),"context":job.context}));}
                match model.infer(&job.history,&job.goal){
                    Ok(raw)=>{let completed=clock();let ms=(completed-started)*1000.;let mut c=mc.lock().unwrap();c.model_count+=1;c.inference_ms=ms;drop(c);
                        if record {log.record(json!({"kind":"inference","id":job.id,"generation":job.generation,"epoch":job.epoch,"completed":completed,"observed":job.observed,"raw":raw,"ms":ms,"context":job.context}));}
                        *pc.lock().unwrap()=Some(Prediction{id:job.id,generation:job.generation,epoch:job.epoch,observed:job.observed,completed,raw,reference:job.reference,ms,context:job.context});
                    }
                    Err(e)=>mc.lock().unwrap().fail(format!("ONNX推理失败：{e}")),
                }
            } else {thread::sleep(Duration::from_millis(1));}
        }
    })?;
    let (sc, sj, sp, sr, sq, hw, pkg, refs, log) = (
        core.clone(),
        jobs.clone(),
        predictions.clone(),
        requests.clone(),
        quit.clone(),
        hardware.clone(),
        package.clone(),
        clips.clone(),
        flight.clone(),
    );
    thread::Builder::new().name("q1-policy-50hz".into()).spawn(move||{
        let mut connection:Option<Socket>=None;let mut next_connect=0.;let mut history=Observation::default();let mut generation=u64::MAX;
        let mut sequence=0u64;let mut session=0u64;let mut initial_sent_at=0.;let mut last_sent_at=clock();
        let mut schedule=Instant::now();let mut state_logged=0.;
        while !sq.load(Ordering::Acquire){
            if connection.is_none()&&clock()>=next_connect {next_connect=clock()+1.;connection=Socket::connect(&socket).ok();}
            let mut disconnected=false;
            if let Some(s)=&connection {
                for _ in 0..64 {match s.receive::<BridgeStatus>() {Ok(Some(b))=>sc.lock().unwrap().bridge=b,Ok(None)=>break,Err(_)=>{disconnected=true;break;}}}
                for _ in 0..16 {let r=sr.lock().unwrap().pop_front();if let Some(r)=r {if s.send(&r).is_err(){disconnected=true;break;}}else{break;}}
            }
            if disconnected {connection=None;let mut c=sc.lock().unwrap();if c.enabled{c.fail("RT连接中断");}c.bridge=BridgeStatus::default();}
            let mut c=sc.lock().unwrap();let now=clock();
            let fresh=c.bridge.sensors.validate(now,hw.state_timeout_s,hw.sensor_skew_s);
            if c.enabled {if let Some(e)=c.bridge.fault.clone(){c.fail(e);}else if let Err(e)=&fresh{c.fail(e.clone());}}
            if fresh.is_ok()&&c.bridge.policy_protocol==PROTOCOL {
                let sensors=c.bridge.sensors.clone();
                if generation!=c.generation {generation=c.generation;history.reset();session=rand::random();initial_sent_at=0.;}
                if let Err(e)=c.task.update_readiness(&refs,&sensors,&hw){if c.enabled{c.fail(e);}}
                if c.enabled&&c.initializing {
                    if !takeover_allowed(c.takeover_began,now,c.operator_at) {c.fail("接管握手或初始操作许可超时，请重新显式启动");}
                    else if let Some(s)=&connection {
                        if c.bridge.session!=Some(session) {
                            let _=s.send(&Request::Arm{session});
                        } else if c.initial_sequence.is_some()&&c.bridge.accepted==c.initial_sequence {
                            c.initializing=false;history.reset();c.phase="POLICY".into();c.event("实测姿态接管已发布，开始统一模型任务");
                        } else {
                            if initial_sent_at==0. {initial_sent_at=now;}
                            if now-initial_sent_at>hw.target_timeout_s {c.fail("初始姿态发布确认超时");}
                            else {sequence+=1;let q=std::array::from_fn(|i|sensors.q[i].clamp(hw.lower[i],hw.upper[i]));let raw=pose_raw(q,pkg.home,pkg.offset);
                                let r=pelvis(&sensors,&hw).unwrap();let target=Target{session,epoch:c.task.epoch,sequence,generated:now,observation:sensors.joints_at.min(sensors.imu_at),expires:now+hw.target_timeout_s,operator_expires:c.operator_at+0.6,moving:false,q,raw,gain_scale:1.};
                                if c.initial_sequence.is_none(){c.initial_sequence=Some(sequence);}
                                // Keep one init target identity while waiting for its actual publication.
                                let target=Target{sequence:c.initial_sequence.unwrap(),..target};
                                if s.send(&Request::PolicyTarget{version:PROTOCOL,target:Box::new(target),reference_rotation:r}).is_err(){c.fail("初始目标发送失败");}
                                c.target=q;
                            }
                        }
                    }
                }
                if !c.initializing {
                    let mut issued_this_tick=false;
                    let previous=c.bridge.published_policy_raw.unwrap_or([0.;22]);
                    let current_ref=c.task.clip.as_ref().and_then(|id|refs.get(id)).map(|clip|c.task.rotation(clip));
                    let goal=if let Some(clip)=c.task.clip.as_ref().and_then(|id|refs.get(id)){clip.goal(c.task.frame,c.task.end)}else{command_goal(&pkg.home,[0.;3])};
                    match (history.build(&sensors,&hw,&pkg,previous,current_ref),goal) {
                        (Ok(x),Ok(goal))=>{c.input_count+=1;let reference=current_ref.unwrap_or_else(||yaw(pelvis(&sensors,&hw).unwrap()));
                            *sj.lock().unwrap()=Some(Job{id:c.input_count,generation:c.generation,epoch:c.task.epoch,observed:sensors.joints_at.min(sensors.imu_at),history:x,goal,reference,context:json!({"task":c.task,"published_raw":previous,"enabled":c.enabled})});
                        }
                        (Err(e),_)|(_,Err(e))=>c.fail(e),
                    }
                    if c.enabled {
                        if c.bridge.session!=Some(session){c.fail("RT会话已变化");}
                        else {
                            let candidate=sp.lock().unwrap();
                            if let Some(p)=candidate.as_ref().filter(|p|p.generation==c.generation&&p.epoch==c.task.epoch&&now>=p.completed&&now-p.completed<hw.target_timeout_s&&now>=p.observed&&now-p.observed<=hw.state_timeout_s) {
                                let mut q=model_target(p.raw,pkg.home,pkg.offset,&hw);let dt=(now-last_sent_at).clamp(0.,0.05) as f32;let limits=&hw.stand_trial.as_ref().unwrap().policy_velocity_limit;
                                for i in 0..22{let step=(limits[i]*dt).min(hw.max_step_rad);q[i]=(c.target[i]+(q[i]-c.target[i]).clamp(-step,step)).clamp(hw.lower[i],hw.upper[i]);}
                                sequence+=1;let raw=p.raw.map(|v|v.clamp(-20.,20.));let t=Target{session,epoch:p.epoch,sequence,generated:p.completed,observation:p.observed,expires:p.completed+hw.target_timeout_s,operator_expires:c.operator_at+0.6,moving:false,q,raw,gain_scale:1.};
                                if let Some(s)=&connection {match s.send(&Request::PolicyTarget{version:PROTOCOL,target:Box::new(t.clone()),reference_rotation:p.reference}) {
                                    Ok(())=>{c.target=q;c.raw=raw;c.inference_ms=p.ms;last_sent_at=now;issued_this_tick=true;c.phase=c.task.mode.to_uppercase();log.record(json!({"kind":"target","at":now,"prediction_id":p.id,"target":t,"reference":p.reference,"context":p.context,"published_policy_sequence":c.bridge.published_policy_sequence}));}
                                    Err(e)=>c.fail(format!("RT目标发送失败：{e}")),
                                }}
                            } else {c.phase="WAITING_MODEL".into();}
                        }
                    }
                    // Reference time advances only on an enabled policy sampling tick with a valid
                    // preceding inference. It is never advanced by browser/RT publication frequency.
                    if c.enabled&&issued_this_tick{if let Err(e)=c.task.advance(&refs,&sensors,&hw){c.fail(e);}}
                }
                if !c.enabled&&c.fault.is_none(){c.phase=if c.bridge.fault.is_some(){"FAULT"}else if c.bridge.released{"RELEASED"}else{"READY"}.into();}
            } else if !c.enabled {c.phase="CONNECTING".into();}
            if now-state_logged>=if c.enabled {0.1}else{1.} {state_logged=now;log.record(json!({"kind":"state","at":now,"policy_protocol":c.bridge.policy_protocol,"phase":c.phase,"enabled":c.enabled,"task":c.task,"bridge":c.bridge}));}
            drop(c);schedule+=Duration::from_millis(20);let n=Instant::now();if n>schedule+Duration::from_millis(20){schedule=n;}thread::sleep(schedule.saturating_duration_since(n));
        }
    })?;
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn initial_ownership_cannot_be_acquired_after_handshake_or_lease_expiry() {
        assert!(takeover_allowed(10., 10.2, 10.1));
        assert!(!takeover_allowed(10., 10.3, 10.29));
        assert!(!takeover_allowed(10., 10.1, 9.));
        assert!(!takeover_allowed(10., 9.9, 10.));
    }
    #[test]
    fn takeover_raw_matches_published_pose_with_model_offset() {
        let raw = pose_raw([0.7; 22], [0.1; 22], [0.1; 22]);
        assert!((raw[0] - 2.).abs() < 1e-6);
        assert_eq!(pose_raw([100.; 22], [0.; 22], [0.; 22]), [20.; 22]);
    }
    #[test]
    fn output_mapping_adds_offset_once_then_clamps_mechanics() {
        let mut h = Hardware::load(std::path::Path::new(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../resources/robots/q1/config/supermimic-stand-trial.json"
        )))
        .unwrap();
        h.lower = [-1.; 22];
        h.upper = [1.; 22];
        let q = model_target([2.; 22], [0.1; 22], [0.1; 22], &h);
        assert!((q[0] - 0.7).abs() < 1e-6);
        assert_eq!(model_target([100.; 22], [0.1; 22], [0.1; 22], &h), [1.; 22]);
    }
}
