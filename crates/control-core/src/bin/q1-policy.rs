#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    control_core::policy_api::run().await
}
