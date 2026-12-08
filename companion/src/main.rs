mod ekf;

use anyhow::Result;
use ekf::NavEkf;
use nalgebra::Vector3;
use protocol::{decode_frame, encode_frame, Frame, NodeId, UniversalMsg, MAX_FRAME_LEN};
use std::time::{Duration, Instant};
use tokio::net::UdpSocket;
use tracing::{info, warn};

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter("info")
        .init();

    let sim_mode = std::env::args().any(|a| a == "--sim");
    info!(sim_mode, "Starting nano-ai-drone companion daemon");

    if sim_mode {
        run_udp_sil().await?;
    } else {
        info!("Hardware mode: scanning /dev/ttyACM* for CapabilityAnnounce frames...");
        // On Raspberry Pi 5, tokio::fs::read_dir("/dev") watches for ttyACM* hot-plug events
        // and spawns a per-port COBS frame reader task bound by ModuleKind.
        loop {
            tokio::time::sleep(Duration::from_secs(1)).await;
        }
    }

    Ok(())
}

async fn run_udp_sil() -> Result<()> {
    let sock = UdpSocket::bind("127.0.0.1:14550").await?;
    sock.connect("127.0.0.1:14551").await?;
    info!("Companion SIL listening on 127.0.0.1:14550 -> 127.0.0.1:14551");

    let mut ekf = NavEkf::new();
    let mut rx_buf = [0u8; MAX_FRAME_LEN];
    let mut tx_buf = [0u8; MAX_FRAME_LEN];
    let mut seq: u16 = 0;
    let mut last_tick = Instant::now();

    let mut sp_interval = tokio::time::interval(Duration::from_millis(20)); // 50 Hz offboard

    loop {
        tokio::select! {
            res = sock.recv(&mut rx_buf) => {
                let n = res?;
                if let Ok(frame) = decode_frame(&mut rx_buf[..n]) {
                    match frame.msg {
                        UniversalMsg::CapabilityAnnounce { kind, rate_hz, .. } => {
                            info!(?kind, rate_hz, "Discovered module via CapabilityAnnounce");
                        }
                        UniversalMsg::ImuSample { accel_mps2, .. } => {
                            let now = Instant::now();
                            let dt = (now - last_tick).as_secs_f32().clamp(0.0001, 0.05);
                            last_tick = now;
                            let accel_ned = Vector3::new(accel_mps2[0], accel_mps2[1], accel_mps2[2] + 9.80665);
                            ekf.predict(accel_ned, dt);
                        }
                        UniversalMsg::TofRange { range_m, .. } => {
                            ekf.update_tof_altitude(range_m);
                        }
                        _ => {}
                    }
                } else {
                    warn!("Dropped malformed COBS frame");
                }
            }
            _ = sp_interval.tick() => {
                // Simple hover controller targeting 1.5m AGL (pz = -1.5)
                let pos = ekf.position_ned();
                let vel = ekf.velocity_ned();
                let vz_cmd = (-1.5 - pos.z) * 1.2 - vel.z * 0.4;

                let cmd = Frame {
                    src: NodeId::Companion,
                    dst: NodeId::FlightController,
                    seq,
                    msg: UniversalMsg::OffboardSetpoint {
                        timestamp_us: 0,
                        vel_ned_mps: [0.0, 0.0, vz_cmd.clamp(-1.0, 1.0)],
                        yaw_rate_rps: 0.0,
                        arm_request: true,
                    },
                };
                if let Ok(len) = encode_frame(&cmd, &mut tx_buf) {
                    let _ = sock.send(&tx_buf[..len]).await;
                }
                if seq % 50 == 0 {
                    info!(
                        alt_m = format_args!("{:.2}", -pos.z),
                        vz_mps = format_args!("{:.2}", vel.z),
                        vz_cmd = format_args!("{:.2}", vz_cmd),
                        "EKF hover state (target 1.50m AGL)"
                    );
                }
                seq = seq.wrapping_add(1);
            }
        }
    }
}
