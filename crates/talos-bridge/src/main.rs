//! `talos-bridge` executable: bypass video streamer for Foxglove Studio.

use std::env;

use anyhow::Result;
use talos_bridge::{serve, Bridge, Config, USAGE};

#[tokio::main]
async fn main() -> Result<()> {
    let arguments: Vec<String> = env::args().skip(1).collect();
    if arguments
        .iter()
        .any(|argument| argument == "--help" || argument == "-h")
    {
        println!("{USAGE}");
        return Ok(());
    }
    let config = Config::parse(arguments.into_iter())?;
    let bridge = Bridge::start(config.clone())?;
    let listener = tokio::net::TcpListener::bind(&config.bind).await?;
    println!(
        "talos-bridge listening on {} topics={:?} fps={}",
        listener.local_addr()?,
        config.topics,
        config.fps
    );
    serve(listener, bridge.shared()).await
}
