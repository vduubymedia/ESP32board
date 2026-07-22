# Firmware Build Manifest — Known-Good 1.0.3

Built and field-validated July 22, 2026.

- File: `firmware-esp32-c3-devkitm-1.bin`
- Size: 1,006,368 bytes
- Firmware label: `1.0.3`
- SHA-256: `B54E7523EDF47C70C084562FF3EA8B26C3A77532AC93F1B24BA4641566C36397`
- Target: PlatformIO environment `esp32-c3-devkitm-1`
- C1/C2 zero-based Modbus PDU offsets: `16384` / `16385`
- Fallback Wi-Fi: AP-only after a failed station connection
- WebSocket: one active client, server heartbeat cleanup, approximately 2 Hz status delivery

The repository build compiled successfully. The physically tested ESP was flashed from the matching functional 1.0.3 source in the field PlatformIO project; repository defaults intentionally do not include the facility Wi-Fi credentials.
