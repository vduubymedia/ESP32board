# PLC communication recovery candidate

Version: `1.4.1-plc-recovery-rc1`. Hardware validation is still required. This candidate addresses transport recovery and diagnostics; it does not establish the cause of the earlier missing PLC replies.

## Preserved configuration

XIAO ESP32C3: UART1, RX GPIO6, TX GPIO7, 38400 baud, 8 data bits, odd parity, 1 stop bit, Modbus slave 1. Device identity remains derived from eFuse. Existing NVS settings, bonds, cycle journal, command authorization, PLC interlocks and actuator-fault handling are preserved.

Telemetry reads use incremental processing with a 2000 ms total exchange budget. A transport failure quarantines late bytes for at least 2000 ms after failure and requires 100 ms observed quiet before new reads resume. This is a finite late-response horizon, not proof against arbitrarily delayed RTU replies. Control exchanges retain a 75 ms budget and queued commands retain a 500 ms lease. Commands are never automatically replayed, and recovery does not clear actuator faults. Existing bounded OFF cleanup is preserved. See [DIAGNOSTIC.md](DIAGNOSTIC.md) and [FORMAT.md](FORMAT.md).

## Build and test

Use Python 3.10+, PlatformIO, and a host C++ compiler supporting the existing g++ flags. From this directory:

```sh
python -m platformio pkg install -e seeed_xiao_esp32c3_antenna
python -m platformio run -e seeed_xiao_esp32c3_antenna
python test/run_native_suites.py
python test/run_pinned_nimble_test.py --out test-results/pinned-nimble
```

Set `CXX` to the host g++ executable path (without compiler flags), or put `g++` on `PATH`. Both test runners report a clear error if no compiler is available. Dependencies default to this candidate's `.deps/seeed_xiao_esp32c3_antenna`; the pinned NimBLE runner accepts `--deps` and `--config`. Its ESP32-C3 SDK headers use PlatformIO's conventional package location under the user's home directory. Native tests do not validate radio behavior or a physical PLC connection.

The two `.cpp` files in `dependency-overrides/NimBLE-Arduino` are modified vendored NimBLE-Arduino 2.5.0 code, not stock upstream files. They preserve existing local BLE security, bonding and advertising behavior. The upstream attribution and terms are in that directory's `LICENSE` and `NOTICE` files.

## Installation limits

`.build/seeed_xiao_esp32c3_antenna/firmware.bin` is an application-only image. It is not a merged factory image, bootloader, partition table, or full-device backup; do not flash it at address zero. Identify the board and installed application partition, make a private backup, and disconnect its PLC cable before installation. Preserve the installed partition layout, NVS, bonds and journal. Generated default partition files do not establish the layout of an existing device.

The initial hardware check is communication-only with a powered PLC, correct cable and no Start/Stop or settings writes. This candidate includes continuous bench setup; it is not a production enrollment-policy release.
