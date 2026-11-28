#![cfg(feature="execution-v3")]
use edge_core::{execution::*,execution_wire::*};
use robot_runtime::execution_v3::*;
use std::sync::{Arc,atomic::{AtomicBool,Ordering}};
struct TelemetryOnly;
impl Publisher for TelemetryOnly {
 fn is_physical(&self)->bool {true}
 fn observe(&mut self,_:&str,_:u64)->Result<Observation,String>{panic!("raw diagnostics must not fabricate control observations")}
 fn readonly_diagnostics(&mut self,now:u64)->Result<serde_json::Value,String>{Ok(serde_json::json!({"mode":"READ_ONLY","generated_at_ns":now,"native_joint_names":["actual-joint"],"native":{"position":[0.1]},"sample_time_verified":false,"blockers":["joint_measurement_time_missing_or_invalid"]}))}
 fn publish(&mut self,_:&Target,_:u64,_:u64)->Result<[f32;22],String>{panic!("readonly runtime must not publish")}
 fn protective_exit(&mut self,_:&str,_:u64,_:u64)->Result<bool,String>{panic!("readonly runtime cannot claim physical stop")}
}
fn binding()->Binding{Binding{robot_id:"q1".into(),hardware_profile:"actual-sdk".into(),model_package:"model".into(),runtime_session:"readonly-boot".into(),control_epoch:1,task_id:"clip".into(),task_generation:1,model_generation:1,mode:Mode::Motion,source:None}}
#[test]
fn readonly_runtime_reports_raw_diagnostics_and_rejects_every_mutation(){
 let mut rt=ChannelRuntime::read_only("readonly-boot",TelemetryOnly).unwrap();
 let response=rt.handle(Request::Observe,10);
 assert!(response.read_only);assert!(response.observation.is_none());assert!(!response.stopped);assert!(response.error.is_none());
 assert_eq!(response.diagnostics.unwrap()["sample_time_verified"],false);
 let b=binding();let t=Target{version:3,binding:b.clone(),sequence:1,observation_sequence:1,source_sequence:None,deadlines:Deadlines{generated_at_ns:10,target_expires_ns:100,observation_expires_ns:100,operator_expires_ns:100,source_expires_ns:None},native_target:[0.;22],policy_action:[0.;29],moving:true};
 for request in [Request::Prepare{binding:b.clone()},Request::Permit{binding:b.clone(),operator_expires_ns:100,human:None},Request::Target{target:t},Request::Fence{binding:b}]{let r=rt.handle(request,20);assert_eq!(r.error.as_deref(),Some("runtime_read_only"));assert_eq!(r.state,"read_only");assert!(r.observation.is_none());assert!(r.receipt.is_none());assert!(!r.stopped);}
 rt.disconnect(30);assert_eq!(rt.state(),"read_only");
}
#[test]
fn actual_authenticated_wire_carries_readonly_diagnostics_without_observation(){
 let listener=std::net::TcpListener::bind("127.0.0.1:0").unwrap();let addr=listener.local_addr().unwrap();let quit=Arc::new(AtomicBool::new(false));let stopped=quit.clone();
 let worker=std::thread::spawn(move||serve(listener,ChannelRuntime::read_only("readonly-boot",TelemetryOnly).unwrap(),ServerConfig{principal:"policy".into(),key:vec![7;32],allow_non_loopback:false},stopped));
 let result=(||{let mut client=V3Client::connect(addr,&[7;32],"policy")?;let response=client.request(Request::Observe)?;assert!(response.read_only);assert!(response.observation.is_none());assert_eq!(response.diagnostics.unwrap()["mode"],"READ_ONLY");Ok::<_,String>(())})();
 quit.store(true,Ordering::Release);worker.join().unwrap().unwrap();result.unwrap();
}
#[test]
fn old_writable_response_json_keeps_its_shape_and_defaults(){
 let old=serde_json::json!({"runtime_session":"b","runtime_received_ns":1,"state":"disarmed","observation":null,"receipt":null,"stopped":true,"error":null});
 let parsed:Response=serde_json::from_value(old.clone()).unwrap();assert!(!parsed.read_only);assert!(parsed.diagnostics.is_none());assert_eq!(serde_json::to_value(parsed).unwrap(),old);
}

#[test]
fn readonly_transport_preflight_checks_loopback_identity_and_private_key_without_binding(){
 use std::os::unix::fs::PermissionsExt;
 let path=std::env::temp_dir().join(format!("q1-readonly-key-{}",rand::random::<u64>()));std::fs::write(&path,[7u8;32]).unwrap();std::fs::set_permissions(&path,std::fs::Permissions::from_mode(0o600)).unwrap();
 let local="127.0.0.1:9733".parse().unwrap();
 assert!(robot_runtime::q1_sdk_entry::preflight_readonly_transport(local,&path,"policy").is_ok());
 for address in ["0.0.0.0:9733","192.168.54.41:9733","127.0.0.1:0"] {assert!(robot_runtime::q1_sdk_entry::preflight_readonly_transport(address.parse().unwrap(),&path,"policy").is_err());}
 for identity in ["","runtime","bad\nidentity"] {assert!(robot_runtime::q1_sdk_entry::preflight_readonly_transport(local,&path,identity).is_err());}
 std::fs::set_permissions(&path,std::fs::Permissions::from_mode(0o644)).unwrap();assert!(robot_runtime::q1_sdk_entry::preflight_readonly_transport(local,&path,"policy").is_err());std::fs::remove_file(path).unwrap();
}
