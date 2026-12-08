# `nano-ai-drone` Universal USB-C Wire Protocol (`PROTOCOL.md`)

Every module (STM32H743 FC, Dual-band L1/L5 GNSS+Mag, Downward 1D ToF LiDAR, Global Shutter Camera, ELRS RX) connects over **USB Type-C (CDC-ACM)** and speaks the same `#![no_std]` binary protocol defined in `protocol/`.

## Frame Format (COBS-Encoded)
Before COBS encoding, the raw payload is:

```text
+------+-----------+---------+---------+-----+--------------------+--------+
| 0xA5 | SchemaVer | SrcNode | DstNode | Seq | UniversalMsg (var) | CRC16  |
| 1 B  | 1 B       | 1 B     | 1 B     | 2 B | postcard bytes     | 2 B LE |
+------+-----------+---------+---------+-----+--------------------+--------+
```

After COBS encoding, a single `0x00` delimiter byte is appended to mark the end of the frame.

- **Sync Byte:** `0xA5`
- **SchemaVer:** `0x01`
- **SrcNode / DstNode:** `NodeId` (`u8`: `0x01` Companion, `0x02` FlightController, `0x03` GnssMag, `0x04` TofLidar, `0x05` Camera, `0x06` ElrsRx, `0xFF` Broadcast)
- **Seq:** `u16` little-endian monotonic sequence number per sender
- **UniversalMsg:** `postcard`-serialized enum
- **CRC16:** `CRC-16/CCITT-FALSE` computed over `[0xA5 .. UniversalMsg]`

## Hot-Plug Auto-Discovery
When any USB-C module is plugged into the Raspberry Pi 5 USB-C Hub HAT, it enumerates as `/dev/ttyACM*` and periodically emits `UniversalMsg::CapabilityAnnounce` until acknowledged. The `companion` daemon listens on all `/dev/ttyACM*` ports, decodes `CapabilityAnnounce`, and dynamically binds the corresponding driver/pipeline without static port assignments.
