#![cfg(feature = "supermimic")]
use policy_runner::adapters::blinkmorph::journal::Journal;
#[test]
fn trace_survives_stop_and_cannot_overwrite_existing() {
    let file = std::env::temp_dir().join(format!(
        "blinkmorph-journal-{}-{}.jsonl",
        std::process::id(),
        rand::random::<u64>()
    ));
    {
        let j = Journal::open(&file, 65536).unwrap();
        j.record(serde_json::json!({"kind":"publication","raw":vec![1.;29],"requested":vec![2.;22],"commanded":vec![2.;22]})).unwrap();
        j.record(serde_json::json!({"kind":"stop","reason":"operator_release"}))
            .unwrap();
    }
    let t = std::fs::read_to_string(&file).unwrap();
    let v: Vec<serde_json::Value> = t
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(v.len(), 2);
    assert_eq!(v[0]["raw"].as_array().unwrap().len(), 29);
    assert_eq!(v[1]["reason"], "operator_release");
    assert!(Journal::open(&file, 65536).is_err());
    std::fs::remove_file(file).unwrap();
}
