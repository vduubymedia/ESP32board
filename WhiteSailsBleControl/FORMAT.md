# PLC recovery and cycle journal formats

Firmware: `1.4.1-plc-recovery-rc1`. Hardware validation is pending.

## Current communication state

The optional status field `rtuLink` is an integer array: `[1, state, uartReady, recoveryCount, lastError]`.

| Index | Meaning |
| --- | --- |
| 0 | Format version, currently 1. |
| 1 | State: 0 serial-ready/idle; 1 exchange/response pending; 2 recovering and draining late bytes; 3 UART unavailable. |
| 2 | UART driver readiness: 0 or 1. |
| 3 | Recovery episodes started, saturating at 65535; not completed attempts or successful PLC reads. |
| 4 | Latest nonzero RTU result, 0–255, including PLC exceptions. Success does not clear it; authorization cancellation is excluded. Zero means no retained error. |

Interpret current state only from a fresh status snapshot. Serial readiness and advancing status do not establish valid PLC data; use the ordinary DS/X/DF quality fields. This metadata never grants control permission.

## Retained first fault

`rtuFirst` remains format version 1: an object containing `v`, `code`, `phase`, `fn`, `addr`, `arg`, `atMs`, `elapsedMs`, `rx`, `buffered`, `sinceRxMs` and `tx`, or null if no first fault has been retained. The first snapshot is immutable until restart and does not describe current PLC health. `rx` and `sinceRxMs` describe software consumption, not timing between bytes on the wire. `tx` is the serial driver's accepted byte count in this version, not proof of electrical transmission or PLC receipt. Older firmware could report the requested length unconditionally.

The new `uart_unavailable` phase uses code 231. It reports zero accepted bytes if readiness fails before the request is written; readiness may also fail after a prior write. These counts do not prove wire transmission. This candidate omits the obsolete passive `late` extension; compatible apps may still parse it from older firmware.

## Internal cycle journal version 1

The SDK locates the existing unencrypted data partition labeled `spiffs`. The adapter validates its type, subtype, alignment and flash bounds. It writes through the partition API and contains no erase, format or NVS operation. Mount initializes a header only after reading the entire partition and verifying every byte is FF. An existing unknown or torn header disables storage. The actual installed layout remains authoritative.

The fixed header occupies 64 bytes. Its fields use little endian byte order. Bytes 0–7 contain `WSCYCLE1`, 8–11 version 1, 12–15 row size 32, 16–23 a nonzero random journal epoch, 24–29 the full six-byte device MAC, 32–35 the partition size, and 60–63 IEEE CRC32 of bytes 0–59. Other bytes are zero. Header initialization writes 32 bytes, then 28 bytes, then its four-byte CRC and verifies the entire header. No controller runs during mount.

Each subsequent row occupies 32 bytes. Byte 0 is the kind, byte 1 flags, bytes 2–5 boot ID, 6–9 cycle start-row cursor, 10–17 monotonic 64-bit milliseconds, 18–27 payload, and 28–31 IEEE CRC32 of bytes 0–27. Kind values are Boot 1, Begin 2, Sample 3, End 4, Gap 5. A Begin payload contains five uint16 DS1–5 settings. Sample and End payloads contain uint16 DS6 pressure at bytes 18–19 and uint32 PLC TD20 pump value at 20–23. Remaining payload bytes are zero.

Every append writes 28 bytes followed by the four-byte CRC and verifies the row. Public `historyCount` advances only over physically occupied, read-verified slots. A failed zero-byte write leaves the cursor unchanged. A partial/torn row occupies its slot permanently and is skipped during replay. A read I/O failure disables the journal and aborts replay without publishing an advancing page cursor. A deliberate reboot/mount is required for recovery. No automatic erasure or reclamation exists.

Boot/global gaps use cycle cursor 0. The initial Boot consumes slot 0 before any Begin, so valid cycle IDs are nonzero. A cycle key combines `device`, `epoch` and the Begin slot. New boot IDs derive from the current append cursor and are checked against retained Boot IDs. `historyReady` means the validated journal is readable. `historyClockReady` becomes true only after the current boot row is read-verified committed. A full journal remains readable after reboot even though it cannot record a new Boot or establish its clock anchor.

Begin flag bit 0 means the start was missed. End bit 0 means the PLC completion signal was observed. Sample, Gap and End flags use bit 1 for PLC/data gap, bit 2 for power interruption and bit 3 for buffer/queue loss. A power-recovery End is lifecycle metadata only. Its time is the last observed extent, never an invented power-off time. Its p/q fields are excluded from pressure trace, peak and sample counts, particularly when no fresh sample was committed before power loss.

The detector runs on fresh PLC data independently of BLE. It samples at 1 Hz, keeps event boundaries, and retains one cycle over phone reconnects. A completed C10/C11 latch cannot create another cycle until a genuine idle/new-start transition. A boot first observed with an active incomplete cycle marks the start missing. Samples cannot exhaust the reserved lifecycle queue space. Overflow remains latched and emits a loss Gap when space returns. The bounded 32-entry RAM queue loses uncommitted entries on power interruption, which recovery marks explicitly.

The main loop appends at most one row only while the command engine is idle and no telemetry read is pending. History replay is command-idle-only, authenticated and limited to eight examined slots per page. It does not mutate the PLC. The preserved control engine and security code own commands, interlocks, enrollment and pairing. Flash operations can delay a newly arriving Stop by one append. Worst-case flash latency and control response still require a disconnected-fixture bench measurement.

For example, a 1,966,080-byte data partition holds `(1966080 - 64) / 32 = 61,438` row slots, including Boot, Begin, End and Gap rows. One uninterrupted 1 Hz cycle therefore permits fewer than 17.07 active hours. More cycles, restarts and gaps reduce retention. Verify the actual installed partition; generated build defaults do not establish its capacity. This first buffer promises neither a month nor rolling retention.

History requests retain the existing version 1 contract. `historyError` replies contain no advancing page cursor. The example files `test/history_fixture.json` and `test/history_power_fixture.json` cover normal and power-interrupted histories. Module history remains local on the phone pending a separate cloud source/time-schema migration.
