# Power Carrier & 4-Port USB-C Hub HAT (`hardware/power-carrier/`)

## Architecture
- **Input:** 4S Li-Ion (12.0V–16.8V, Molicel P28A/P42A)
- **Primary Buck BEC:** Synchronous 5.1V / 5A continuous USB-C PD buck converter (powers Raspberry Pi 5 8GB + NVMe SSD + peripherals without undervoltage throttling)
- **USB-C Hub:** 4-port USB 2.0/3.0 Type-C Hub IC connected to Raspberry Pi 5 USB-C / USB 3.0 host port:
  - Port 1: STM32H743 Flight Controller (`USB_OTG_FS` CDC-ACM)
  - Port 2: Dual-band L1/L5 GNSS + Magnetometer
  - Port 3: Downward 1D ToF LiDAR
  - Port 4: Global Shutter Camera / ELRS RX
