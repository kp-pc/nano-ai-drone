<div align="center">

# `nano-ai-drone`

**100% Custom-Coded, Open-Source 5" Autonomous AI Quadrotor in Rust**  
*Zero off-the-shelf flight stacks — no ArduPilot, PX4, Betaflight, ROS2, or MAVLink.*

[![Rust](https://img.shields.io/badge/Rust-no__std%20%2B%20tokio-orange?logo=rust)](https://www.rust-lang.org/)
[![MCU](https://img.shields.io/badge/FC-STM32H743%20%40%20480MHz-blue)](https://www.st.com/)
[![Companion](https://img.shields.io/badge/Companion-Raspberry%20Pi%205%20(8GB)-red?logo=raspberrypi)](https://www.raspberrypi.com/)
[![Protocol](https://img.shields.io/badge/Bus-All--USB--C%20COBS%2BCRC16-brightgreen)](./PROTOCOL.md)
[![License](https://img.shields.io/badge/License-MIT%20OR%20Apache--2.0-lightgrey)](#)

</div>

---

## System Architecture

Every sensor, radio, and the flight controller connects to the **Raspberry Pi 5** over a **Universal All-USB-C Modular Bus** using a shared `#![no_std]` binary protocol (`COBS + CRC16 + postcard`). Modules announce themselves on plug-in via `CapabilityAnnounce` for zero-config hot-swap discovery.

```mermaid
flowchart LR
    subgraph Airframe["5-inch Deadcat Carbon Frame (225mm, 12° Sweep, ~750g AUW)"]
        direction LR
        BAT["4S Li-Ion Pack<br/>(Molicel P28A / P42A)"] --> BEC["5.1V / 5A USB-C PD<br/>Buck BEC + 4-Port Hub"]
        BEC --> PI["Raspberry Pi 5 (8GB)<br/>tokio Autonomous Daemon<br/>6-State EKF + Vision"]

        FC["STM32H743 FC<br/>2 kHz Bare-Metal Rust<br/>ICM-42688-P + DShot600"] <-->|"USB-C CDC-ACM"| BEC
        GNSS["Dual-Band L1/L5<br/>GNSS + Mag"] -->|"USB-C CDC-ACM"| BEC
        TOF["Downward 1D<br/>ToF LiDAR"] -->|"USB-C CDC-ACM"| BEC
        CAM["Global Shutter<br/>Camera"] -->|"USB-C / MIPI"| PI
        ELRS["ELRS RX<br/>(CRSF)"] -->|"UART / USB-C"| FC
    end
```

---

## Control & Estimation Pipeline

```mermaid
sequenceDiagram
    participant Sim as STM32H743 FC / 6-DOF Sim
    participant Bus as COBS + CRC16 + postcard
    participant Pi5 as Pi 5 Companion (tokio)

    Sim->>Bus: CapabilityAnnounce (ModuleKind, rate_hz)
    Bus->>Pi5: Auto-bind /dev/ttyACM* or UDP SIL
    loop 200 Hz - 2 kHz
        Sim->>Pi5: ImuSample (accel, gyro, temp)
        Sim->>Pi5: TofRange (altitude AGL)
        Pi5->>Pi5: 6-State NavEkf (predict + update)
    end
    loop 50 Hz
        Pi5->>Sim: OffboardSetpoint (vel_ned, yaw_rate, arm)
        Sim->>Sim: 2 kHz Rate PID + X-Mixer -> DShot600
    end
```

---

## Hardware Specifications

| Subsystem | Choice | Key Specs |
| :--- | :--- | :--- |
| **Airframe** | Custom 5" Deadcat Unibody | 4.0mm 3K Carbon Fiber, `225mm` wheelbase, `12°` front sweep (props outside camera FOV) |
| **Target AUW** | ~650g – 850g | Within India Micro category (`≤ 2 kg`), ~22–32 min endurance |
| **Propulsion** | 4× 2004 / 2205 (2200–2500KV) | 5" bi-blade / tri-blade props, DShot600 |
| **Battery** | 4S 18650 / 21700 Li-Ion | Molicel P28A (2800mAh) or P42A (4200mAh) |
| **Flight Controller** | STM32H743 (`embassy-stm32`) | 480 MHz, 2 kHz inner loop, SPI ICM-42688-P, hardware watchdog |
| **Companion** | Raspberry Pi 5 (8GB) + NVMe | `tokio` async daemon, 6-state EKF, hot-plug `/dev/ttyACM*` |

---

## Repository Layout

```text
nano-ai-drone/
├── Cargo.toml                  # Workspace root (protocol, companion, sim)
├── PROTOCOL.md                 # COBS + CRC16 + postcard wire specification
├── protocol/                   # #![no_std] shared binary framing crate
├── firmware/                   # Bare-metal STM32H743 Rust FC (embassy-stm32)
│   └── src/
│       ├── main.rs             # 480 MHz init + 2 kHz deterministic loop
│       ├── drivers.rs          # ICM-42688-P SPI, DShot600 DMA, CRSF, Watchdog
│       └── control.rs          # 2 kHz rate PID + quadrotor X-mixer
├── companion/                  # Raspberry Pi 5 tokio autonomous daemon
│   └── src/
│       ├── main.rs             # Hot-plug /dev/ttyACM* + UDP SIL mode
│       └── ekf.rs              # 6-state NED navigation EKF
├── sim/                        # 750g 6-DOF desktop physics simulator (UDP)
└── hardware/
    ├── frame/                  # Parametric OpenSCAD 5" Deadcat frame
    └── power-carrier/          # 5.1V/5A USB-C PD BEC + 4-port hub notes
```

---

## Quick Start (Desktop SIL)

Run the 6-DOF physics simulator and the Raspberry Pi 5 companion daemon locally over UDP using the exact same `protocol/` crate:

```bash
# Terminal 1: Start the 750g 5" quadrotor simulator (127.0.0.1:14551)
cargo run -p sim

# Terminal 2: Start the companion daemon in SIL mode (127.0.0.1:14550)
cargo run -p companion -- --sim
```

You will see the companion fuse `ImuSample` + `TofRange` in the 6-state `NavEkf` and command a smooth climb to **1.50m AGL**:

```text
INFO companion: EKF hover state (target 1.50m AGL) alt_m=-0.00 vz_mps=0.00 vz_cmd=-1.80
INFO companion: EKF hover state (target 1.50m AGL) alt_m=0.72  vz_mps=-0.77 vz_cmd=-0.64
INFO companion: EKF hover state (target 1.50m AGL) alt_m=1.23  vz_mps=-0.33 vz_cmd=-0.19
INFO companion: EKF hover state (target 1.50m AGL) alt_m=1.40  vz_mps=-0.11 vz_cmd=-0.07
INFO companion: EKF hover state (target 1.50m AGL) alt_m=1.47  vz_mps=-0.03 vz_cmd=-0.03
```
