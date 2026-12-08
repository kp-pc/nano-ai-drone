# `nano-ai-drone`

**100% custom-coded, open-source 5" autonomous AI quadrotor** built from scratch in Rust — zero off-the-shelf flight stacks (no ArduPilot, PX4, Betaflight, ROS2, or MAVLink).

## Architecture Overview
- **Airframe:** 5" Deadcat 4.0mm 3K Carbon Fiber (`225mm` wheelbase, `12°` front arm sweep, native `58×49mm` Raspberry Pi 5 + `30.5×30.5mm` / `20×20mm` FC stack mounts), ~650g–850g AUW.
- **Flight Controller (`firmware/`):** STM32H743 running bare-metal `#![no_std]` Rust (`embassy-stm32` + `embassy-usb` CDC-ACM) with a 2 kHz deterministic inner control loop, SPI ICM-42688-P IMU driver, DShot600 timer+DMA motor output, CRSF ELRS RX decoder, and hardware watchdog failsafe.
- **Companion Computer (`companion/`):** Raspberry Pi 5 (8GB) running a `tokio` autonomous daemon with hot-plug `/dev/ttyACM*` auto-discovery, 6-state navigation EKF, Global Shutter vision pipeline, offboard velocity setpoint generator, and localhost UDP SIL mode.
- **Universal All-USB-C Bus (`protocol/`):** `#![no_std]` COBS + CRC16 + `postcard` binary framing over USB-C CDC-ACM (`[0xA5 | SchemaVer | SrcNode | DstNode | Seq | UniversalMsg | CRC16 | 0x00]`).
- **Desktop SIL Simulator (`sim/`):** 6-DOF rigid-body 750g 5" quadrotor physics simulator communicating over UDP using `protocol/`.
- **Hardware (`hardware/`):** Parametric OpenSCAD 5" Deadcat frame (`hardware/frame/unibody_50_pi5_usbc.scad`) and 4-port USB-C hub + 5.1V/5A buck BEC carrier notes (`hardware/power-carrier/`).

## Quick Start (Desktop SIL)
```bash
# Terminal 1: Start 6-DOF physics simulator
cargo run -p sim

# Terminal 2: Start companion daemon in UDP SIL mode
cargo run -p companion -- --sim
```
