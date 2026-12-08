use anyhow::Result;
use nalgebra::Vector3;
use protocol::{decode_frame, encode_frame, Frame, ModuleKind, NodeId, UniversalMsg, MAX_FRAME_LEN};
use std::time::Duration;
use tokio::net::UdpSocket;
use tracing::info;

const MASS_KG: f32 = 0.750; // 750g 5-inch autonomous cruiser
const GRAVITY_MPS2: f32 = 9.80665;

struct QuadPlant {
    pos_ned: Vector3<f32>,
    vel_ned: Vector3<f32>,
    vel_sp_ned: Vector3<f32>,
    armed: bool,
}

impl QuadPlant {
    fn new() -> Self {
        Self {
            pos_ned: Vector3::zeros(),
            vel_ned: Vector3::zeros(),
            vel_sp_ned: Vector3::zeros(),
            armed: false,
        }
    }

    fn step(&mut self, dt: f32) -> Vector3<f32> {
        let accel_ned = if self.armed {
            // Simple inner-loop velocity-tracking thrust model
            let kp_vel = 4.0;
            let des_accel_z = (self.vel_sp_ned.z - self.vel_ned.z) * kp_vel;
            let thrust_accel_z = (des_accel_z - GRAVITY_MPS2).clamp(-22.0, 0.0);
            Vector3::new(
                (self.vel_sp_ned.x - self.vel_ned.x) * kp_vel,
                (self.vel_sp_ned.y - self.vel_ned.y) * kp_vel,
                thrust_accel_z + GRAVITY_MPS2,
            )
        } else {
            Vector3::new(0.0, 0.0, GRAVITY_MPS2)
        };

        self.vel_ned += accel_ned * dt;
        self.pos_ned += self.vel_ned * dt;

        // Ground contact constraint (z = 0 in NED)
        if self.pos_ned.z > 0.0 {
            self.pos_ned.z = 0.0;
            if self.vel_ned.z > 0.0 {
                self.vel_ned.z = 0.0;
            }
        }

        // Specific force measured by IMU (a_ned - g_ned)
        Vector3::new(accel_ned.x, accel_ned.y, accel_ned.z - GRAVITY_MPS2)
    }
}

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter("info")
        .init();

    let sock = UdpSocket::bind("127.0.0.1:14551").await?;
    sock.connect("127.0.0.1:14550").await?;
    info!(
        mass_kg = MASS_KG,
        "6-DOF 5-inch quadrotor SIL simulator listening on 127.0.0.1:14551 -> 127.0.0.1:14550"
    );

    let mut plant = QuadPlant::new();
    let mut tx_buf = [0u8; MAX_FRAME_LEN];
    let mut rx_buf = [0u8; MAX_FRAME_LEN];
    let mut seq: u16 = 0;

    // Announce simulated FC to companion
    let announce = Frame {
        src: NodeId::Sim,
        dst: NodeId::Companion,
        seq,
        msg: UniversalMsg::CapabilityAnnounce {
            kind: ModuleKind::Simulator,
            fw_major: 0,
            fw_minor: 1,
            rate_hz: 200,
        },
    };
    if let Ok(len) = encode_frame(&announce, &mut tx_buf) {
        let _ = sock.send(&tx_buf[..len]).await;
    }

    let dt = 0.005_f32; // 200 Hz physics step
    let mut tick = tokio::time::interval(Duration::from_millis(5));

    loop {
        tokio::select! {
            _ = tick.tick() => {
                seq = seq.wrapping_add(1);
                let specific_force = plant.step(dt);

                let imu = Frame {
                    src: NodeId::Sim,
                    dst: NodeId::Companion,
                    seq,
                    msg: UniversalMsg::ImuSample {
                        timestamp_us: seq as u64 * 5000,
                        accel_mps2: [specific_force.x, specific_force.y, specific_force.z],
                        gyro_rps: [0.0, 0.0, 0.0],
                        temp_c: 32.0,
                    },
                };
                if let Ok(len) = encode_frame(&imu, &mut tx_buf) {
                    let _ = sock.send(&tx_buf[..len]).await;
                }

                if seq % 4 == 0 {
                    let tof = Frame {
                        src: NodeId::TofLidar,
                        dst: NodeId::Companion,
                        seq,
                        msg: UniversalMsg::TofRange {
                            timestamp_us: seq as u64 * 5000,
                            range_m: (-plant.pos_ned.z).max(0.02),
                            signal_quality: 255,
                        },
                    };
                    if let Ok(len) = encode_frame(&tof, &mut tx_buf) {
                        let _ = sock.send(&tx_buf[..len]).await;
                    }
                }
            }
            res = sock.recv(&mut rx_buf) => {
                if let Ok(n) = res {
                    if let Ok(frame) = decode_frame(&mut rx_buf[..n]) {
                        if let UniversalMsg::OffboardSetpoint { vel_ned_mps, arm_request, .. } = frame.msg {
                            plant.armed = arm_request;
                            plant.vel_sp_ned = Vector3::new(vel_ned_mps[0], vel_ned_mps[1], vel_ned_mps[2]);
                        }
                    }
                }
            }
        }
    }
}
