//! Simulated multicopters (Holybro X500) for exercising the ground station without SITL.
//!
//! cargo run --example sim_vehicle [-- --ardupilot] [--sysid N] [--count N] [--speed-error E] [ADDRESS]
//!
//! The default address is udpout:127.0.0.1:14550. `--count N` simulates N vehicles with the system IDs
//! from `--sysid` up; they alternate between PX4 and ArduPilot and stand next to each other. `--speed-error E`
//! makes vehicle i fly (1 − i × E) of the commanded speed, to test formation speed control.

#[path = "../src/sim.rs"]
mod sim;

use std::sync::Arc;
use std::sync::atomic::AtomicBool;

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let ardupilot = args.iter().any(|a| a == "--ardupilot");
    let value = |flag: &str| {
        args.iter()
            .position(|a| a == flag)
            .and_then(|i| args.get(i + 1)?.parse::<u32>().ok())
    };
    let first = value("--sysid").unwrap_or(1);
    let count = value("--count").unwrap_or(1).max(1);
    let speed_error: f64 = args
        .iter()
        .position(|a| a == "--speed-error")
        .and_then(|i| args.get(i + 1)?.parse().ok())
        .unwrap_or(0.0);
    let address = args
        .iter()
        .enumerate()
        .find(|(i, a)| {
            !a.starts_with("--")
                && (*i == 0 || !matches!(args[i - 1].as_str(), "--sysid" | "--count" | "--speed-error"))
        })
        .map(|(_, a)| a.clone())
        .unwrap_or("udpout:127.0.0.1:14550".into());

    let firmwares: Vec<bool> = (0..count).map(|i| ardupilot ^ (i % 2 == 1)).collect();
    for v in sim::start(
        &address,
        first,
        &firmwares,
        speed_error,
        &Arc::new(AtomicBool::new(false)),
    ) {
        v.join().unwrap_or(Ok(()))?;
    }
    Ok(())
}
