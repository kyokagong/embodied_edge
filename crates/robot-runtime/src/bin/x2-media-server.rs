use clap::Parser;
use robot_runtime::adapters::x2::media_server::{serve, MediaServerConfig};
use std::path::PathBuf;

#[derive(Parser, Debug)]
#[command(
    name = "x2-media-server",
    about = "Pure-Rust read-only RGB/Depth/LiDAR/Map HTTP & SSE server for Lingxi X2"
)]
struct Args {
    #[arg(long, default_value = "127.0.0.1")]
    host: String,
    #[arg(long, default_value_t = 9741)]
    port: u16,
    #[arg(
        long,
        default_value = "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud_down_sampling"
    )]
    lidar_topic: String,
    #[arg(long, default_value_t = true, action = clap::ArgAction::Set)]
    enable_v4l2: bool,
    #[arg(long, default_value = "/agibot/data/var/MapManagerModule")]
    maps_dir: PathBuf,
}

#[tokio::main]
async fn main() {
    let args = Args::parse();
    let cfg = MediaServerConfig {
        host: args.host,
        port: args.port,
        lidar_topic: args.lidar_topic,
        enable_v4l2: args.enable_v4l2,
        maps_dir: args.maps_dir,
    };
    if let Err(err) = serve(cfg).await {
        eprintln!("x2-media-server fatal: {err}");
        std::process::exit(1);
    }
}
