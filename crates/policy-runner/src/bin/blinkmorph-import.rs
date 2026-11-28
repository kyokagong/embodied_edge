use clap::Parser;
use std::path::PathBuf;
#[derive(Parser)]
struct Options {
    #[arg(long)]
    source: PathBuf,
    #[arg(long, default_value = "resources/policies/q1/blinkmorph")]
    destination: PathBuf,
}
fn main() {
    let o = Options::parse();
    match policy_runner::adapters::blinkmorph::release::import(&o.source, &o.destination) {
        Ok(m) => println!("{}", serde_json::to_string_pretty(&m).unwrap()),
        Err(e) => {
            eprintln!("blinkmorph-import: {e}");
            std::process::exit(2)
        }
    }
}
