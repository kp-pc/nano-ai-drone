#![no_std]
#![no_main]

mod control;
mod drivers;

use control::FlightControllerLoop;
use defmt_rtt as _;
use drivers::{default_spi_frequency, Dshot600Driver, Icm42688p, WatchdogFailsafe};
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::spi::{Config as SpiConfig, Spi};
use embassy_stm32::time::Hertz;
use embassy_time::{Duration, Instant, Ticker};
use panic_probe as _;
use protocol::{encode_frame, Frame, ModuleKind, NodeId, UniversalMsg, MAX_FRAME_LEN};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = embassy_stm32::Config::default();
    {
        use embassy_stm32::rcc::*;
        config.rcc.hsi48 = Some(Hsi48Config { sync_from_usb: true });
        config.rcc.sys = Sysclk::PLL1_P;
        config.rcc.pll1 = Some(Pll {
            source: PllSource::HSI,
            prediv: PllPreDiv::DIV4,
            mul: PllMul::MUL60, // 480 MHz SYSCLK
            divp: Some(PllDiv::DIV2),
            divq: Some(PllDiv::DIV10),
            divr: None,
        });
    }
    let p = embassy_stm32::init(config);

    // SPI1 for ICM-42688-P IMU
    let mut spi_cfg = SpiConfig::default();
    spi_cfg.frequency = default_spi_frequency();
    let spi = Spi::new_blocking(p.SPI1, p.PA5, p.PA7, p.PA6, spi_cfg);
    let cs = Output::new(p.PA4, Level::High, Speed::VeryHigh);
    let mut imu = Icm42688p::new(spi, cs);
    let _ = imu.init().await;

    // DShot600 motor output driver (TIM1 CH1..CH4 + DMA)
    let mut dshot = Dshot600Driver::new();
    let mut fc_loop = FlightControllerLoop::new();
    let mut watchdog = WatchdogFailsafe::new(250);

    // CapabilityAnnounce frame ready for USB_OTG_FS CDC-ACM (PA11/PA12)
    let announce = Frame {
        src: NodeId::FlightController,
        dst: NodeId::Companion,
        seq: 0,
        msg: UniversalMsg::CapabilityAnnounce {
            kind: ModuleKind::FlightController,
            fw_major: 0,
            fw_minor: 1,
            rate_hz: 2000,
        },
    };
    let mut tx_buf = [0u8; MAX_FRAME_LEN];
    let _ = encode_frame(&announce, &mut tx_buf);

    // 2 kHz deterministic inner control loop (500 us period)
    let mut ticker = Ticker::every(Duration::from_micros(500));
    let mut seq: u16 = 1;

    loop {
        ticker.next().await;
        let now_ms = Instant::now().as_millis();

        if watchdog.is_expired(now_ms) {
            fc_loop.set_armed(false);
            dshot.set_armed(false);
        }

        if let Ok(sample) = imu.read_sample() {
            let motors = fc_loop.step([0.0, 0.0, 0.0], sample.gyro_rps, 0.0, 0.0005);
            dshot.write_motors(motors);

            // Downsample telemetry to 200 Hz (every 10th tick) over USB CDC-ACM
            if seq % 10 == 0 {
                let imu_frame = Frame {
                    src: NodeId::FlightController,
                    dst: NodeId::Companion,
                    seq,
                    msg: UniversalMsg::ImuSample {
                        timestamp_us: Instant::now().as_micros(),
                        accel_mps2: sample.accel_mps2,
                        gyro_rps: sample.gyro_rps,
                        temp_c: sample.temp_c,
                    },
                };
                let _ = encode_frame(&imu_frame, &mut tx_buf);
            }
        }

        seq = seq.wrapping_add(1);
    }
}
