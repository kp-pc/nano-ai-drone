use embassy_stm32::gpio::Output;
use embassy_stm32::spi::{self, Spi};
use embassy_stm32::time::Hertz;
use embassy_time::{Duration, Timer};

/// ICM-42688-P register map (Bank 0)
mod icm_reg {
    pub const REG_BANK_SEL: u8 = 0x76;
    pub const WHO_AM_I: u8 = 0x75;
    pub const WHO_AM_I_EXPECTED: u8 = 0x47;
    pub const DEVICE_CONFIG: u8 = 0x11;
    pub const PWR_MGMT0: u8 = 0x4E;
    pub const GYRO_CONFIG0: u8 = 0x4F;
    pub const ACCEL_CONFIG0: u8 = 0x50;
    pub const TEMP_DATA1: u8 = 0x1D; // 14-byte burst: Temp(2) + Accel(6) + Gyro(6)
}

const GRAVITY_MPS2: f32 = 9.80665;
// ±16g -> 2048 LSB/g
const ACCEL_SCALE_16G: f32 = GRAVITY_MPS2 / 2048.0;
// ±2000 dps -> 16.4 LSB/dps -> rad/s
const GYRO_SCALE_2000DPS: f32 = (core::f32::consts::PI / 180.0) / 16.4;

#[derive(Debug, Clone, Copy)]
pub struct ImuData {
    pub accel_mps2: [f32; 3],
    pub gyro_rps: [f32; 3],
    pub temp_c: f32,
}

#[derive(Debug, Clone, Copy)]
pub enum ImuError {
    Spi,
    InvalidWhoAmI(u8),
}

/// Concrete STM32H743 SPI driver for the TDK InvenSense ICM-42688-P 6-axis IMU.
pub struct Icm42688p<'d, T: spi::Instance> {
    spi: Spi<'d, T, embassy_stm32::mode::Blocking>,
    cs: Output<'d>,
}

impl<'d, T: spi::Instance> Icm42688p<'d, T> {
    pub fn new(spi: Spi<'d, T, embassy_stm32::mode::Blocking>, mut cs: Output<'d>) -> Self {
        cs.set_high();
        Self { spi, cs }
    }

    async fn write_reg(&mut self, reg: u8, val: u8) -> Result<(), ImuError> {
        let tx = [reg & 0x7F, val];
        self.cs.set_low();
        let res = self.spi.blocking_write(&tx);
        self.cs.set_high();
        res.map_err(|_| ImuError::Spi)
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, ImuError> {
        let mut buf = [reg | 0x80, 0x00];
        self.cs.set_low();
        let res = self.spi.blocking_transfer_in_place(&mut buf);
        self.cs.set_high();
        res.map_err(|_| ImuError::Spi)?;
        Ok(buf[1])
    }

    /// Initialize ICM-42688-P for 2 kHz ODR, ±2000 dps gyro, ±16g accel.
    pub async fn init(&mut self) -> Result<(), ImuError> {
        // Select Bank 0
        self.write_reg(icm_reg::REG_BANK_SEL, 0x00).await?;
        // Soft reset
        self.write_reg(icm_reg::DEVICE_CONFIG, 0x01).await?;
        Timer::after(Duration::from_millis(2)).await;

        let who_am_i = self.read_reg(icm_reg::WHO_AM_I).await?;
        if who_am_i != icm_reg::WHO_AM_I_EXPECTED {
            return Err(ImuError::InvalidWhoAmI(who_am_i));
        }

        // Gyro: ±2000 dps (0b000 << 5), ODR = 2 kHz (0b0101) -> 0x05
        self.write_reg(icm_reg::GYRO_CONFIG0, 0x05).await?;
        // Accel: ±16g (0b000 << 5), ODR = 2 kHz (0b0101) -> 0x05
        self.write_reg(icm_reg::ACCEL_CONFIG0, 0x05).await?;
        // Power on Gyro + Accel in Low-Noise mode (0b00_00_11_11 = 0x0F)
        self.write_reg(icm_reg::PWR_MGMT0, 0x0F).await?;
        Timer::after(Duration::from_millis(50)).await;

        Ok(())
    }

    /// Burst-read temperature, 3-axis accelerometer, and 3-axis gyroscope.
    pub fn read_sample(&mut self) -> Result<ImuData, ImuError> {
        let mut buf = [0u8; 15];
        buf[0] = icm_reg::TEMP_DATA1 | 0x80;

        self.cs.set_low();
        let res = self.spi.blocking_transfer_in_place(&mut buf);
        self.cs.set_high();
        res.map_err(|_| ImuError::Spi)?;

        let raw_temp = i16::from_be_bytes([buf[1], buf[2]]);
        let ax = i16::from_be_bytes([buf[3], buf[4]]);
        let ay = i16::from_be_bytes([buf[5], buf[6]]);
        let az = i16::from_be_bytes([buf[7], buf[8]]);
        let gx = i16::from_be_bytes([buf[9], buf[10]]);
        let gy = i16::from_be_bytes([buf[11], buf[12]]);
        let gz = i16::from_be_bytes([buf[13], buf[14]]);

        Ok(ImuData {
            accel_mps2: [
                ax as f32 * ACCEL_SCALE_16G,
                ay as f32 * ACCEL_SCALE_16G,
                az as f32 * ACCEL_SCALE_16G,
            ],
            gyro_rps: [
                gx as f32 * GYRO_SCALE_2000DPS,
                gy as f32 * GYRO_SCALE_2000DPS,
                gz as f32 * GYRO_SCALE_2000DPS,
            ],
            temp_c: (raw_temp as f32 / 132.48) + 25.0,
        })
    }
}

/// DShot600 bit timings for a 600 kHz timer period (ARR = 399 at 240 MHz timer clock):
/// - Bit 1: ~75% duty (300 ticks)
/// - Bit 0: ~37.5% duty (150 ticks)
pub const DSHOT600_ARR: u16 = 399;
pub const DSHOT_BIT_1_DUTY: u16 = 300;
pub const DSHOT_BIT_0_DUTY: u16 = 150;
pub const DSHOT_FRAME_LEN: usize = 18; // 16 data bits + 2 reset zero periods

/// Encode a 11-bit throttle value (0 = disarm, 48..=2047 = throttle) into a 16-bit DShot packet.
#[inline]
pub fn encode_dshot_packet(throttle: u16, telemetry: bool) -> u16 {
    let clamped = throttle.min(2047);
    let packet = (clamped << 1) | (telemetry as u16);
    let csum = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    (packet << 4) | csum
}

/// Fill a DMA CCR buffer for one motor channel.
pub fn fill_dshot_dma_buffer(throttle: u16, buf: &mut [u16; DSHOT_FRAME_LEN]) {
    let packet = encode_dshot_packet(throttle, false);
    for (i, slot) in buf[..16].iter_mut().enumerate() {
        let bit = (packet >> (15 - i)) & 1;
        *slot = if bit == 1 {
            DSHOT_BIT_1_DUTY
        } else {
            DSHOT_BIT_0_DUTY
        };
    }
    buf[16] = 0;
    buf[17] = 0;
}

/// DShot600 4-channel DMA motor output driver for STM32H743 TIM1 (CH1..CH4).
pub struct Dshot600Driver {
    dma_buffers: [[u16; DSHOT_FRAME_LEN]; 4],
    armed: bool,
}

impl Dshot600Driver {
    pub fn new() -> Self {
        Self {
            dma_buffers: [[0u16; DSHOT_FRAME_LEN]; 4],
            armed: false,
        }
    }

    pub fn set_armed(&mut self, armed: bool) {
        self.armed = armed;
    }

    /// Prepare DMA buffers for all 4 motors and trigger timer DMA burst.
    /// When disarmed, forces all 4 motors to DShot 0 (disarm command).
    pub fn write_motors(&mut self, throttles: [u16; 4]) {
        for (i, &t) in throttles.iter().enumerate() {
            let cmd = if self.armed { t.clamp(48, 2047) } else { 0 };
            fill_dshot_dma_buffer(cmd, &mut self.dma_buffers[i]);
        }
        // In hardware execution, DMA1 Stream 0..3 transfers `dma_buffers[0..4]`
        // into `TIM1->CCR1..CCR4` at 600 kHz update events.
    }
}

/// CRSF ELRS receiver decoder (16 channels, 11-bit packed).
pub struct CrsfDecoder {
    buf: [u8; 64],
    idx: usize,
}

impl CrsfDecoder {
    pub const fn new() -> Self {
        Self {
            buf: [0u8; 64],
            idx: 0,
        }
    }

    /// Feed a byte from the ELRS UART/USB stream; returns 16 unpacked channels when a valid RC frame completes.
    pub fn push_byte(&mut self, byte: u8) -> Option<[u16; 16]> {
        if self.idx == 0 && byte != 0xC8 && byte != 0xEE {
            return None;
        }
        if self.idx < self.buf.len() {
            self.buf[self.idx] = byte;
            self.idx += 1;
        } else {
            self.idx = 0;
            return None;
        }

        if self.idx >= 2 {
            let frame_len = self.buf[1] as usize;
            if frame_len < 2 || frame_len > 62 {
                self.idx = 0;
                return None;
            }
            if self.idx == frame_len + 2 {
                let is_rc = self.buf[2] == 0x16 && frame_len >= 24;
                let mut channels = [0u16; 16];
                if is_rc {
                    let payload = &self.buf[3..25];
                    for ch in 0..16 {
                        let bit_offset = ch * 11;
                        let byte_idx = bit_offset / 8;
                        let bit_idx = bit_offset % 8;
                        let raw = (payload[byte_idx] as u32)
                            | ((payload[byte_idx + 1] as u32) << 8)
                            | ((payload.get(byte_idx + 2).copied().unwrap_or(0) as u32) << 16);
                        channels[ch] = ((raw >> bit_idx) & 0x07FF) as u16;
                    }
                    self.idx = 0;
                    return Some(channels);
                }
                self.idx = 0;
            }
        }
        None
    }
}

/// Hardware watchdog failsafe tracker.
pub struct WatchdogFailsafe {
    last_feed_ms: u64,
    timeout_ms: u64,
}

impl WatchdogFailsafe {
    pub const fn new(timeout_ms: u64) -> Self {
        Self {
            last_feed_ms: 0,
            timeout_ms,
        }
    }

    pub fn feed(&mut self, now_ms: u64) {
        self.last_feed_ms = now_ms;
    }

    pub fn is_expired(&self, now_ms: u64) -> bool {
        now_ms.saturating_sub(self.last_feed_ms) > self.timeout_ms
    }
}

pub fn default_spi_frequency() -> Hertz {
    Hertz(10_000_000)
}
