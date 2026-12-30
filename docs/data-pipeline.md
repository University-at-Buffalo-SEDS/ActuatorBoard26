# Actuator Board data pipeline

This document traces every Actuator Board (AB) input and output report, from
the pin to where the Ground Station (GS) stores it. Every number below comes
from the source. File and line references are relative to this repository
unless they name `GroundStation26/`. Values were checked against the `dev`
branch on 2026-11-22.

The AB has **no SD card and no data log**. Everything that is kept goes over
SEDSnet to the GS. The board's analog inputs are three Hall current-sense
channels. They are electrical observations only:

- The N2O and N2 channels are compared against expected output state, and the
  comparison never aborts.
- The igniter channel is published as `AB_IGNITER_SENSE`.

The AB has no igniter continuity measurement. The igniter's fault pin is an
output of its current sensor (U10), which is not trusted. A launch does not read
it. The igniter button does: while the pin is low, "on" does nothing.

## 1. Overview

```mermaid
flowchart LR
  subgraph Inputs
    N2O["N2O Hall sense<br/>PA0 ADC1 IN1"]
    N2["N2 Hall sense<br/>PA1 ADC1 IN2"]
    IGN["Igniter Hall sense<br/>PA2 ADC1 IN3"]
    FAULT["Driver fault pins<br/>PC1 N2O, PC2 N2, PC3 igniter"]
    DIE["MCU die temp + VREFINT<br/>ADC1 internal"]
  end
  subgraph Acquisition
    SW["Safety task:<br/>software start, about 20 Hz"] --> ADC1["ADC1 3-rank scan, 12-bit"]
    N2O --> ADC1
    N2 --> ADC1
    IGN --> ADC1
    ADC1 --> DMA["DMA1 Ch1 normal, 3 words"]
    DMA -->|"TC IRQ"| ISR["HAL_ADC_ConvCpltCallback"]
    ISR -->|"igniter_sense_capture"| LATEST["latest igniter sample<br/>counts, time, sequence"]
    ISR -->|"semaphore + frame"| SAFE["Safety task<br/>mismatch check (diagnostic only)"]
    FAULT -->|"read at turn-on"| MAIN["Main task<br/>commands, igniter, valves, fill drive"]
    DIE -->|"5 s"| TEMP["board_temperature_poll"]
  end
  LATEST -->|"5 Hz, latest value"| ROUTER["SEDSnet router<br/>Telemetry thread"]
  TEMP --> ROUTER
  MAIN -->|"UMBILICAL_STATUS, AB_FILL_*"| ROUTER
  SAFE -->|"abort request"| MAIN
  ROUTER --> CAN["FDCAN2 to gateway"] --> GS["Ground Station<br/>rolling SQLite ring"]
  GS -->|"ACTUATOR_COMMAND, AB_FILL_DRIVE_SETTINGS,<br/>HEARTBEAT, FLIGHT_STATE, ABORT"| CAN
  VB["Valve Board"] -->|"ACTUATOR_COMMAND 12/13/16 | 0x80, 14"| CAN
```

The sampling, control and publishing schedule:

```mermaid
sequenceDiagram
  participant SAFE as Safety task (thread 6)
  participant ADC as ADC1 scan + DMA TC ISR (prio 6)
  participant MAIN as Main task (thread 6)
  participant NET as Telemetry thread (5)
  loop every ~51 ms (50-tick sleep + 1 tick)
    SAFE->>SAFE: heartbeat check, temperature poll (5 s)
    SAFE->>ADC: HAL_ADC_Start_DMA (3 ranks)
    ADC-->>SAFE: frame + semaphore (wait <= 50 ticks)
    SAFE->>SAFE: mismatch mask (only when abort allowed)
  end
  loop every 1 tick
    MAIN->>MAIN: drain commands, launch sequence, fill drive
    MAIN->>NET: UMBILICAL_STATUS on change and every 500 ms
  end
  loop every 1 tick
    NET->>NET: CAN RX, discovery, BOARD_HEALTH (5 s), AB_IGNITER_SENSE (200 ms)
    NET->>NET: timesync, queues (1 ms budget), abort report retry
  end
```


**CAN link format v2** (`Core/Inc/can_link.h`, identical on every board): frames
carry no payload header. The 11-bit identifier is band (bits 8..7: `0x000`
controls/ACKs/heartbeat, `0x080` metadata, `0x100` data) | board token (bits
6..3) | frame kind (bits 2..0: SINGLE, FIRST, MIDDLE, LAST, plus a PAD bit whose
frame ends in its pad length). A side frame of up to 64 B is one frame; up to
128 B (`CAN_LINK_MAX_PACKET`, the SDK CAN side frame cap) is FIRST + LAST of 64
B each. Band and board order arbitration exactly as the version 1 identifiers
`band | board` did. Reassembly keeps one 128-byte slot per (board, band) stream
(`CAN_BUS_REASM_SLOTS`); a lost fragment leaves an orphan or a packet that
fails its SEDSnet CRC32. Version 1 sent a 9-byte `'S' 'D'` header in every
frame (55 B per fragment).

## 2. Threads, ISRs, timers and DMA

ThreadX ticks at 1000 Hz (`Core/Inc/tx_user.h:240`). A lower number means a
higher priority. No thread uses time slicing.

| Context | Priority | Period / trigger | Work | Source |
|---|---|---|---|---|
| Telemetry thread | 5 | `tx_thread_sleep(1)` loop | CAN RX drain, `board_health_poll` + `igniter_sense_poll` inside discovery polling, timesync, OTA, `process_all_queues_timeout(1)`, abort report (at most 1/s), ADC-start warning (at most every 10 s) | `Core/Src/telemetry_thread.c:127-192`, `telemetry_poll_discovery` and `telemetry_poll_timesync` in `Core/Src/telemetry.c` |
| Main task | 6 | `tx_thread_sleep(1)` loop; 10 ticks while aborted | Drains all queued commands, Launch sequence, fill drive, status publication | `Core/Src/main_task.c:596-689` |
| Safety task | 6 | 50 ticks (`SAFETY_CHECK_PERIOD_TICKS`) + ADC wait | GS link loss (1500 ms drives off, 10 s Abort), die temperature, ADC1 scan, mismatch check | `Core/Src/safety_task.c:19-25,377-415` |
| DMA1_Channel1 IRQ (ADC1) | NVIC 6 | end of each 3-rank scan | Captures the igniter sample, posts the frame and semaphore | `Core/Src/main.c:563`, `Core/Src/safety_task.c:422-440` |
| TIM1 update IRQ | NVIC 5 | stepper step timer (1 MHz count, ARR = period − 1) | Stepper pulse counting for plumbing retract | `Core/Src/stm32g4xx_hal_msp.c:100`, `Drivers/stepper_stuff/stepper_driver.c:75,224` |
| FDCAN2 IT0/IT1 IRQ | NVIC 6 | CAN RX/TX | Fills a 64-frame RX ring | `Core/Src/stm32g4xx_hal_msp.c:328-330`, `Core/Src/can_bus.c:180` |
| USB_LP IRQ | NVIC 5 | USB | CDC debug | `Core/Src/stm32g4xx_hal_msp.c:476` |
| TIM6 (HAL tick) | NVIC 15 | 1 kHz | `HAL_IncTick` | `Core/Inc/stm32g4xx_hal_conf.h:184` |

ADC1 is in scan mode with 3 conversions, software start, no continuous mode and
2.5-cycle sampling (`Core/Src/main.c:227-290`). DMA is normal mode on
DMA1_Channel1 (`Core/Src/stm32g4xx_hal_msp.c:175-182`). Each loop of the safety
task starts exactly one scan, so the sample rate equals the loop rate: about
1000 / (50 + 1) ≈ 19.6 Hz.

**CAN time-sync transmit stamps.** A time sync send (priority 254) asks
`can_tx_queue_watch_next()` to watch the next submit; the FDCAN TX-complete
interrupt stamps its last fragment and `telemetry_poll_timesync()` passes the
stamp to `seds_router_note_frame_sent()`. Every path that loses the watched
packet returns the watch to idle so the next exchange arms again: expiry
(`CAN_TX_MAX_AGE_MS`) or reset while queued, the bus-off reset of a hardware
buffer, a refused or oversize submit, a send refused before the queue
(`can_tx_queue_watch_disarm()` after `can_bus_send_large`), and a completion
that never arrives (abandoned after `CAN_TX_MAX_AGE_MS`).
`g_can_tx_watch_abandoned` counts them; `tests/test_can_tx_queue.py` covers
each path. Before this, an expiry or a bus-off left the watch stuck and CAN
time sync used queue-handoff stamps until reboot. The code is the same as on
GW, PB, RF and DAQ.
`tests/test_can_timesync_clock.py` runs this queue between two real SEDSnet
routers: the board's network time and the age of a station stamp (what the
Launch and Deploy checks read) stay within 1 ms of the station before and after
each of those losses, and transmit stamps resume.

## 3. Channels and streams

### 3.1 Analog and digital inputs

| Item | Igniter current sense | N2O current sense | N2 current sense | Driver fault pins | Die temperature / VDDA |
|---|---|---|---|---|---|
| Sensor | ACS71240-045B5 + unity buffer (`docs/igniter-sense.md`) | ACS711 + ×28 amplifier (`docs/hall-current-sense-audit.md`) | same as N2O | driver FAULT outputs | STM32 TS, VREFINT |
| Pin / ADC | PA2, ADC1 IN3, rank 3 | PA0, ADC1 IN1, rank 1 | PA1, ADC1 IN2, rank 2 | PC1 (N2O), PC2 (N2), PC3 (igniter), active low (`solenoid_driver.c:26-28`, `igniter_driver.c:24-27`) | ADC1 internal |
| Sample rate | ≈ 19.6 Hz | ≈ 19.6 Hz | ≈ 19.6 Hz | read once per turn-on request | 0.2 Hz (`board_temperature.c:14-17`) |
| Read rate | 5 Hz publish of the newest sample (`igniter_sense.c:41`) | each sample, while abort is allowed | same | – | 5 s |
| Filtering | none. Latest value; decimated about 4:1, no averaging | none | none | none | none |
| Processing | raw counts. Valid when not faulted and age ≤ 250 ms. Saturated at 0 or 4095. VDDA from VREFINT, valid 1620–3600 mV and age ≤ 6000 ms (`igniter_sense_math.h:88-134`) | compared with the expected output: closed 0–128 counts, open 256–4095 (`safety_task.c:31-42,266-276`) | same limits (`safety_task.c:44-55`) | `solenoidOn`/`igniterOn` refuse when the pin is low | factory calibration |
| Units / calibration | counts and VDDA mV. Amperes are explicitly unsupported (`IGNITER_SENSE_FLAG_CURRENT_UNSUPPORTED`) | counts, uncalibrated | counts, uncalibrated | – | 0.01 °C |
| SD save | none | none | none | none | none |
| Network type | `AB_IGNITER_SENSE` (id 106291377, u32×12) | no samples. `BOARD_HEALTH` words 19–20 report the channel as untrusted plus the latched mismatch bit | same | none | `BOARD_HEALTH` word 1 |
| Send rate | ≤ 5 Hz | – | – | – | 5 s; 200 ms when a new command refusal is pending (`board_health.c:31-33`) |
| Reliability / priority | reliable Off, priority 0, GROUND_STATION (`config/sedsnet.json`) | – | – | – | Off, 0 |
| Egress | `seds_router_log_bytes_ex(..., true)` from the telemetry thread (`igniter_sense.c:65-66`). CAN data band `0x105` (`board_can_priority.h`). Frames older than 1000 ms are dropped (`CAN_TX_MAX_AGE_MS` in `can_tx_queue_pump`, `can_tx_queue.c`) | – | – | – | same |
| Latency | ≤ 51 ms sample age + ≤ 200 ms publish phase. The sample time is carried in the payload | – | – | turn-on only | ≤ 5 s |

`AB_IGNITER_SENSE` words (`Core/Src/igniter_sense.c:59-64`):

| Word | Content |
|---|---|
| 0 | version 1 |
| 1 | flags |
| 2–3 | boot id |
| 4 | sequence |
| 5–6 | sample uptime ms |
| 7 | raw counts |
| 8 | VDDA mV |
| 9 | sample age ms |
| 10 | reference age ms |
| 11 | hardware profile 1 |

Flag bits: 1 sample valid, 2 reference valid, 4 saturated, 8 current
unsupported, 16 ADC fault.

ADC2 IN3 (PA6, `H_BRIDGE_ADC`) is configured (`Core/Src/main.c:312-337`) but
never started or read.

### 3.2 Output state and fill-drive streams

| Stream | SEDSnet type (reliable, priority) | Trigger / rate | Payload | Source |
|---|---|---|---|---|
| Output state | `UMBILICAL_STATUS` (Ordered, 200) | Immediately after each change. All four are published every 500 ms (`UMBILICAL_STATUS_PERIOD_TICKS`). Failed reports retry every 100 ms with the latest cached value | `[cmd_id, 0/1]`. IDs: 7 igniter, 8 plumbing retracted, 9 N2 open, 10 N2O open. The state is the **cached software state** (`g_igniter_on` and the others), not a register readback. Submitted at once on the calling task, stamped by router network time (`telemetry_log_umbilical_status` in `telemetry.c`) | `main_task.c:47,87-109`, `Core/Inc/status_report_retry.h:17-41` |
| Fill drive status | `AB_FILL_DRIVE_STATUS` (Ordered, 200, 40 B) | Reply to each `AB_FILL_DRIVE_SETTINGS` v1 query or set. Result retries every 100 ms until accepted | result, mode, epoch, busy, remaining ms, identity | `Core/Src/fill_settings.c:98-111,198-215` |
| Fill motion status | `AB_FILL_MOTION_STATUS_V2` (Ordered, 200, 56 B) | Reply to a version-2 query | snapshot including provenance and remaining ms of the 25 s window | `Core/Src/fill_settings.c:90-97`, `Core/Inc/fill_motion.h:9` |
| Automatic abort | `ABORT` string | Once per abort epoch, retried at most 1/s | `SEDS_AUTO_ABORT_V1:<reason>`, at most 44 B (checked at compile time against `TELEMETRY_ABORT_TEXT_MAX`, 96 B, the station's ABORT cap, so a relayed copy fits one radio frame) | `Core/Src/telemetry_thread.c:88-125` |
| ADC start failure | `WARNING` | at most every 10 s | fixed text | `Core/Src/telemetry_thread.c:73-86` |
| Health | `BOARD_HEALTH` (Off, 0) | 5 s, or 200 ms on a new refusal | uptime, watchdog, allocator, CAN TX/RX counters, last refusal (words 16–18), Hall current-sense status (words 19–20, tag `CSN1`: bits 0–3 N2O/N2/igniter/H-bridge untrusted, bit 8 mismatch abort compiled in, bits 16–18 mismatch mask latched since boot), die temperature | `Core/Src/board_health.c:20-70` |

### 3.3 Commands and acknowledgements

```mermaid
sequenceDiagram
  participant SRC as GS or VB
  participant NET as AB Telemetry thread
  participant Q as thread_comm (depth 16)
  participant MAIN as AB Main task
  SRC->>NET: ACTUATOR_COMMAND u8 (Ordered, prio 200)
  NET->>NET: cutoff/stale check, refusal noted in BOARD_HEALTH
  alt 16 | 0x80 Overpressure abort
    NET->>NET: thread_comm_request_automatic_abort
  else other
    NET->>Q: admit (SEDS_ERR on a full queue so SEDSnet retries)
  end
  MAIN->>Q: drain all queued
  MAIN->>MAIN: timestamp check, apply under state owner
  MAIN->>SRC: UMBILICAL_STATUS (cached state, immediately)
```

- Command IDs (`Core/Inc/board_commands.h`): 7 igniter on, 8 retract plumbing,
  9 N2 open, 10 N2O open, 11 igniter off, 12 N2 close, 13 N2O close, 14
  igniter (Launch) sequence, 15 extend plumbing (only invalidates provenance),
  16 overpressure abort.
- Bit 0x80 tags an automatic command, accepted only for 9, 10, 12, 13 and 16
  (`Valve_Command_handler` in `telemetry.c`). The VB sends 12 | 0x80, 13 | 0x80 and 16 | 0x80 on
  an overpressure relief trip. 14 alone is refused as interlock.
- Refusals: a stale command, an abort, an unready store or an out-of-date
  timestamp is refused with a reason code. Of the automatic commands only an open
  refused by the link-loss hold is reported. The latest refusal is published in
  `BOARD_HEALTH` words 16–18 within 200 ms (`main_task.c:412-428`,
  `board_health.c:31-55`).
- Igniter Launch sequence: starts only through `LAUNCH_EXCHANGE` with the Valve Board
  (`safety-abort-reporting.md`). The igniter turns on at the time the Valve Board gave,
  5 s after the press, if its CONFIRM arrived before (`launch_link.c`). It stays on for
  10 000 ms, followed by a 1500 ms restart holdoff (`main_task.c`).
- Plumbing (QD) retract, two drives (`fill_settings` mode; no saved record
  means the factory stepper default):
  - **Auxiliary** (how the QD retracts on the vehicle): holds
    `BACKUP_VALVE_EN` (PD2) on for `FILL_DURATION_MS` = 25 s
    (`fill_motion.h`, `fill_motion.c`). PD2 drives the backup-valve channel
    (`Solenoid_Drive.SchDoc`: Q11 2N7002 → LTV-817 → IRFR9024 high side,
    +12 V on the 2-pin P4). The QD actuator's own limit switch cuts it off
    at the end of its travel, expected within the 25 s; PD2 stays on to the
    end of the timer. The AB has no input from that
    switch (P4 carries only the actuator's power) and no current sense on
    this channel. It ends the retraction on its timer and reports it complete
    (`UMBILICAL_STATUS` 8 = 1, motion lifecycle complete) whether or not the
    switch tripped. The operator checks by eye that the QD has disconnected;
    the GS has no QD-disconnect confirmation or gate (decision of 25 Nov
    2026). Risk: travel was earlier quoted as 20–30 s and has not been re-measured;
    25 s was chosen. An
    actuator that needs more than 25 s stops short of its switch, and the
    visual check is what catches it. The 45 s overdrive this replaces is in
    the history.
    The same `FILL_DURATION_MS` is the minimum-delay window in the motion
    provenance (`fill_motion_status.c`) for either drive. The stepper's own
    move below is unchanged.
  - **Legacy stepper**: `PLUMBING_RETRACT_MOTOR_STEPS` 200 000 ×
    `PLUMBING_RETRACT_GEARBOX_RATIO` 100 = 20 000 000 STEP pulses at
    `PLUMBING_RETRACT_STEP_PERIOD_US` 30 µs (`main_task.c:56-59`), through
    the stepper's 100:1 gearbox, so it turns very slowly. Timing: SYSCLK
    = HSI 16 MHz / PLLM 4 × PLLN 85 / PLLR 2 = 170 MHz, APB2 /1, so TIM1
    clocks at 170 MHz. PSC 169 gives a 1 MHz count, and
    `stepperStartMoveTimer` sets ARR = 29 (RCR 0, no one-pulse mode, no
    DMA). That makes one 3 µs CH3N pulse on PB1 and one update interrupt
    every 30 µs (33.3 kHz). The ISR counts the pulses down
    (`stepper_driver.c`). 20 000 000 × 30 µs = **600 s**. The DRV8825's
    MODE0–2 are tied to 3V3 (1/32 microstep) and its nFAULT drives only an
    LED. The stepper has no limit-switch or end-stop input either, so it
    ends only on the count, a Stop, an Abort or an epoch change. History:
    40 000 at 80 µs (3.2 s), then 200 000 at 40 µs (8 s), then the ×100
    gearbox factor at 30 µs (cd329ab).
- Board-side latency from command receipt to output change: one telemetry
  loop plus one main-task pass, ≈ 1–2 ms.

### 3.4 Safety logic

| Function | Rule | Debounce / latency | Source |
|---|---|---|---|
| Link-loss close | no GS heartbeat for 1500 ms after at least one, before Launch: igniter, nitrogen and nitrous drives off, no Abort; opening commands held, also with the drives already off, until the link has been back for 1 s, and from boot until it has been up for 1 s (`safety-abort-reporting.md`) | checked about every 51 ms | `safety_task.c` `safety_check_heartbeat`, `thread_comm.c` `thread_comm_link_loss_close` |
| Heartbeat abort | no GS heartbeat for 10 s: above Idle always, at Startup/Idle only after a link-loss close. No `ABORT` is sent to other boards | same | `safety_task.c` `safety_check_heartbeat`, `thread_comm.c` `thread_comm_request_local_abort` |
| Initial heartbeat abort | no heartbeat ever, for 5000 ms after entering an active state. No `ABORT` is sent to other boards | same | `safety_task.c` `safety_check_heartbeat` |
| Hall mismatch | 10 consecutive mismatching scans (about 0.5 s). Diagnostic only: the abort is behind the compile-time option `AB_HALL_MISMATCH_ABORT` (CMake, default OFF), which refuses to build while the channels are marked untrusted (`current_sense_trust.h`) | none | `safety_task.c:25,350-375` |
| Overpressure abort | `ACTUATOR_COMMAND` 16 \| 0x80 from the VB or GS → automatic abort | immediate | `Valve_Command_handler` in `telemetry.c` |
| Abort safe state | igniter, N2, N2O, backup valve and H-bridge enables low; stepper asleep. Statuses every 500 ms | main loop runs every 10 ticks while aborted | `main_task.c:167-188,631-652` |

## 4. Where each stream is stored

### 4.1 Summary

| Stream | Saved on the AB | Reaches the GS | Saved by the GS |
|---|---|---|---|
| `AB_IGNITER_SENSE` | no | yes | raw packet row, plus derived `IGNITER_SENSE_STATUS` and `IGNITER_SENSE_SIGNAL` rows |
| `UMBILICAL_STATUS` 7–10 | no | yes | synthetic `VALVE_STATE` row (igniter, N2, N2O, retract) |
| `AB_FILL_DRIVE_STATUS`, `AB_FILL_MOTION_STATUS_V2` | the drive selection is persisted in internal flash (`fill_settings.c:155-175`) | yes | in memory and `backend/data/actuator_plumbing.json`; **not in recordings** |
| `BOARD_HEALTH` | no | yes | raw row with the payload |
| `ABORT`, `WARNING` | no | yes | abort history; `alerts` table |
| N2O/N2 Hall counts | no | no | – |

### 4.2 Ground Station

All paths are in `GroundStation26/backend/src/`.

- **Decode.**
  - `UMBILICAL_STATUS` is handled at ingress (`main.rs:2089-2130`) and
    accepted only when cmd 7–13 comes from `AB` (`telemetry_task.rs:2357-2363`).
    It is applied to the `VALVE_STATE` row (`telemetry_task.rs:2099-2121`).
  - Fill drive and motion status go to `actuator_plumbing::receive_status` and
    `receive_motion_status`, then return early, before the recorder
    (`main.rs:2074-2084`).
  - `AB_IGNITER_SENSE` goes to `igniter_sense::observe`
    (`telemetry_task.rs:3134-3200`). Volts = counts · VDDA / (4095 · 1000).
  - `BOARD_HEALTH` also feeds the AB command gate (`telemetry_task.rs:2850-2852`).
- **Rolling recording.** SQLite segments of 64 MB in
  `data/recordings/rolling/segment_<UTC>.db`, with a ring budget of up to 50 GB
  (`recording_store.rs:190-244`). Every decoded sample is kept with its raw
  packet (`telemetry_task/derived.rs:47-54`). Rows are batched by 256 rows or
  8 ms.
- **Event captures.** Every table row in the window is copied to
  `data/recordings/events/<kind>/<stamp>_<label>/recording.db`. Windows
  (pre/post): Launch 600/300 s, Abort 300/300 s, Igniter 120/120 s, Fill
  120/120 s (`recording_store.rs:127-161`). Fill drive status never appears
  in a capture.
- **Burn report.** The GS has no dedicated burn report. The generic report
  studio (`recording_report.rs`) renders `VALVE_STATE` and the igniter rows on
  request and stores nothing.
- **Board SD attachments.** The AB has no SD card. The GS attaches only FC
  (`irec*`) and DAQ (`DAQ*`) CSV files (`recording_store/board_sd.rs:58-74`).
- **Command confirmation.** The GS sets a pending target and clears it when a
  matching `UMBILICAL_STATUS` arrives. After 5000 ms without a match, both the
  pending and confirmed state are dropped (`state.rs:33-34`).

## 5. Known gaps and bugs found

No firmware was changed. Items are ordered by operational impact.

1. **Fixed (kept disabled on purpose): Hall mismatch protection.** The
   commented-out abort is gone. The abort is now the compile-time option
   `AB_HALL_MISMATCH_ABORT` (CMake option, default OFF) with
   `SAFETY_ABORT_CURRENT_MISMATCH` (6) as its reason. The N2O/N2 ACS711 paths
   saturate and the H-bridge Hall sensor is wired in parallel with the motor
   (`docs/hall-current-sense-audit.md`); the igniter sensor runs a 5 V part
   from 3V3. `Core/Inc/current_sense_trust.h` marks all four channels
   untrusted, and the build fails if the abort is enabled while any channel it
   acts on is still marked untrusted. The mismatch mask is still counted for
   diagnostics and is reported, never acted on, in `BOARD_HEALTH` words 19–20
   (tag `CSN1`). `AB_IGNITER_SENSE` keeps its `CURRENT_UNSUPPORTED` flag.
   Tests: `tests/test_drive_pins_and_current_sense.py`,
   `tests/test_board_health.py`.
2. **Status reports a cached state, not hardware.** `UMBILICAL_STATUS` sends
   `g_nitrogen_open`, `g_nitrous_open` and `g_igniter_on`
   (`main_task.c:87-93`, `status_report_retry.h:17-27`). The VB instead reads
   registers back. Neither board proves physical valve position.
3. **Fixed: SIG pins were written as outputs.** Checked against
   `Schematic.pdf` (Altium, rev A, 2026-10-06) and `ActuationBoard.ioc`:
   - p.2 (`STM32.SchDoc`): PB3 `N2_Valve_EN`, PB4 `N20_Valve_EN` and PB7
     `Igniter_EN` are output ports. PB12 `Igniter_Sig`, PB13 `N2_Sig` and
     PB14 `N20_Sig` are input ports (arrows into the MCU), like PB11
     `General_Fault_Sig` and PB15 `Stepper_BCKWD_Sig`.
   - p.3 (`Solenoid_Drive.SchDoc`): `N2_Valve_EN`/`N20_Valve_EN` → 100R →
     2N7002 gate with a 10k pull-down (Q7/R25, Q4/R18) → LTV-827 opto →
     IRFR9024 high-side switch (Q2/Q3).
   - p.7 (`Igniter_Circuit.SchDoc`): `Igniter_EN` → 100R → 2N7002 (Q26, 10k
     pull-down R72) → LTV-817 → IRFR5305 (Q24).
   - p.8 (`Connectors.SchDoc`): the `*_Sig` nets only reach the J6 ribbon
     cable (pins 7, 8, 9).
   - The current-sense outputs are separate nets: `N2_ADC` PA1, `N20_ADC`
     PA0, `Igniter_ADC` PA2, and the `*_FAULT` lines on PC1–PC3.

   So the SIG lines are ribbon-cable inputs, neither drives nor current
   sense, and the firmware already drove the real enables (`NITROGEN_PIN`
   PB3, `NITROUS_PIN` PB4, `IGNITER_PIN` PB7). The solenoid driver, the
   safe-off paths and recovery no longer write the SIG pins, and recovery no
   longer reports their ODR bits (mask bits 32/64 stay reserved, always 0).
   The drives are written low before `HAL_GPIO_Init` makes them outputs, and
   their 10k gate pull-downs hold them off through reset, so nothing glitches
   on. `tests/test_drive_pins_and_current_sense.py` checks the `.ioc`,
   `main.h`, the init order and that no code writes a SIG pin.
4. **Misleading warning text.** The ADC-start warning says "continuity sensing
   unavailable" (`telemetry_thread.c:81`). The AB ADC measures Hall current
   sense, not continuity.
5. **No igniter continuity data.** The fault pin is read only inside
   `igniterOn` (igniter button, not the launch) and is never published.
   `AB_IGNITER_SENSE` reports raw counts with amperes flagged unsupported.
   The GS docs say amperes are recorded as unavailable
   (`GroundStation26/docs/igniter-sense.md`), but the GS code stores an
   uncalibrated nominal estimate in that slot
   (`GroundStation26/backend/src/igniter_sense.rs:1-20,213-219`).
6. **Igniter sense is decimated without a filter.** The ≈ 19.6 Hz scan
   samples a single point (2.5-cycle sampling time). Only the newest sample
   is published, at 5 Hz.
7. **Fill drive history is not in recordings.** `AB_FILL_*` status packets
   return before the recorder (`GroundStation26/backend/src/main.rs:2074-2084`),
   so captures and reports cannot show drive state.
8. **Unbounded command drain.** The main task drains every queued command in
   one pass (`main_task.c:654-657`). The VB limits this to 4 per pass. With
   the queue depth of 16 this is bounded, but one pass can be long.
9. **Unused configured ADC.** ADC2 IN3 (`H_BRIDGE_ADC`) is configured but
   never sampled (`main.c:312-337`).
