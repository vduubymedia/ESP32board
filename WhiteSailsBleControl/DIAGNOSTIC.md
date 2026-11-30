# PLC communication recovery diagnostics

Version: `1.4.1-plc-recovery-rc1`. Hardware is unvalidated. The candidate replaces persistent transport lockout with bounded recovery; it does not prove that a cable, adapter or PLC is healthy.

## Timing and recovery

Telemetry reads advance incrementally within a 2000 ms total exchange budget while BLE ingress and status remain serviced. A queued control command may wait only within its existing 500 ms lease; expiry prevents its write. New telemetry reads do not start during an active control operation, so Hold/OFF handling is not put behind a newly started read. Control exchanges retain their 75 ms budget, bounded OFF cleanup and echo checks. No Start, Stop or settings command is automatically replayed. Recovery does not clear an actuator uncertainty fault or bypass control interlocks.

A transport failure invalidates telemetry quality and enters recovery. Bounded loop steps discard late bytes for at least 2000 ms after the failure, then require 100 ms observed quiet and UART readiness before allowing new reads. Discarded bytes never become healthy telemetry. Modbus RTU has no transaction identifier: this finite horizon cannot distinguish an arbitrarily late, same-shaped response. Practical timing still needs a physical bench check.

The old 2 ms software-consumption-gap rejection is removed. Slave, function, length, CRC, echo, trailing-byte checks and overall deadlines remain. UART1 stays on RX GPIO6/TX GPIO7 at 38400 8O1, slave 1.

## Interpreting the app

`rtuLink` describes the current transport state only while its status snapshot is fresh. Serial-ready/idle does not mean PLC data is healthy. Its recovery count is the number of recovery episodes started, not completed recoveries or successful PLC reads. The latest nonzero RTU result, including PLC exceptions, is retained after success; authorization cancellation is excluded. DS/X/DF quality remains authoritative for those readings.

`rtuFirst` is the first retained fault of this boot, not current PLC health. This version reports the UART driver's accepted byte count as `tx`; the app labels it **Serial write reported**. Acceptance does not prove electrical transmission or PLC receipt. Older firmware's Arduino wrapper could report the requested count unconditionally, so an old `tx:8` is also not proof of eight bytes on the wire.

The `uart_unavailable` phase uses error 231 when the serial interface is unavailable; receive timeout uses 226. Error 232 represents local transport withholding during recovery, not a PLC exception. The old passive `late` extension is no longer emitted; the app retains compatibility with older firmware that supplies it. [FORMAT.md](FORMAT.md) defines the fields.

## Physical validation

Identify the intended module and use a backed-up application-only installation with its PLC cable unplugged. Then, with the press stopped, attach the correct communication cable to a powered PLC before powering the module. Check fresh status, DS/X/DF quality and reconnect behavior without Start/Stop or settings writes. A later controlled communication-loss check must show recovery and genuinely fresh valid readings; a changing timestamp alone is insufficient.

No RX bytes or visible PLC activity does not by itself localize the failure to firmware, wiring, the adapter or the PLC port. Native tests and driver counts do not establish electrical delivery. Leave the corrected RX6/TX7 pins unchanged for this candidate.
