# ActuatorBoard26 firmware

**Firmware design** · [SDD (PDF)](docs/ActuatorBoard26-SDD.pdf) · [Editable source](docs/sdd/README.md) · [Overleaf ZIP](docs/ActuatorBoard26-SDD-Overleaf.zip)

Valve confirmations (`UMBILICAL_STATUS`) request reliable ordered delivery. Deploy
the matching schema on GroundStation and gateway/router firmware as well; older
schemas used unordered delivery. Confirmation reports the actual driver state,
including rejected open requests. Ordering does not guarantee a latency bound
when packets are lost or a route is unavailable.
SEDSNet 4.0.31 uses final-destination ACKs to gate ordered streams across
shared CAN and Gateway; retries preserve order without hop-level CAN sequencing.

This firmware targets the STM32G491 and builds as a SEDS LaunchCore factory
image. CMake fetches rolling SEDSNet `main` and LaunchCore 4.2.0 (pinned commit `543945e`, signed tag `v4.2.0`) and SEDS CoreLib 0.1.1
(pinned commit; the shared BOARD_HEALTH words, the error log and the safety-type
declaration, see
[docs/corelib.md](docs/corelib.md)) during configure; no Git submodules are required.

The board keeps one bootloader (`LAUNCHCORE_BOOTLOADER_COPIES 0` in
`Bootloader/launchcore_config.h`, which the application's LaunchCore sources
include too): two copies and a first stage would need about 60 KiB, more than
the 32 KiB bootloader region. The bootloader version is 3 (LaunchCore 4.0.0
builds report 2, earlier ones 1). The application updates over the air by delta only; a
new bootloader needs a wired factory flash.

The bootloader is a LaunchCore 3.0 signing bootloader: it installs and runs
only images signed with the team key (`keys/seds-signing.pub`), so
`./build.py build` signs the image and asks for the key passphrase;
`--no-sign` builds a bench bootloader instead. See
[docs/launchcore-security.md](docs/launchcore-security.md) for the layout,
signing, provisioning and the flash profile.

Bootloader thermal protection (LaunchCore `docs/thermal.md`, STM32G4 driver,
LaunchCore 3.5.0 or newer): the bootloader reads the ADC1 temperature sensor with the factory
calibration, corrected for the real VDDA with VREFINT, and from 80 C slows down
by pausing the CPU (it holds the chip at or below 90 C and speeds up again at or
below 75 C). It never changes the clock, which also drives UART4 (recovery) and FDCAN. At 100 C it
writes a marker to `TAMP->BKP23R` and enters Standby; the IWDG restarts it about
every 4 s, and while the chip is still at or above 95 C it goes straight back
to Standby. Boots and installs are never deferred: an install cut off this way
resumes after the restart. Before the jump the ADC is returned to reset state
for the application's own setup. Options: `Bootloader/launchcore_config.h`. The
STM32G491RET6 (temperature suffix 6) has a maximum junction temperature of
105 C; the power-down point (100 C) is below it.

Boot-info handoff (LaunchCore `docs/boot_info.md`, version 1.1): just before the
jump the bootloader writes a 128-byte no-init block at `0x20000000`, the first
bytes of SRAM, which neither image's startup code loads or zeroes and which the
bootloader's own data and stack never use. The application reads it once at
start-up (`Core/Src/board_boot_info.c`) and keeps the thermal fields: the
bootloader's last and hottest chip temperature, its slow-down step and its
flags. When the flags say the board restarted after a thermal power-down or the
chip was hot (80 C or more) in the bootloader, the application sends one
`WARNING` text to the ground station after boot. It is information only: no
valve, actuator, launch, abort, link-loss or watchdog behaviour depends on it.
A block that is missing or fails its CRC (for example after a power cycle with
no bootloader run) means "nothing known". SRAM keeps its contents over a reset, so an app started
by a debugger without the bootloader may see the previous boot's block and
send the warning again (debug only).

LaunchCore generates both GNU linker scripts directly from
`Bootloader/board_config.h`. Named linker regions distinguish bootloader and
firmware usage, and the final memory-report target prints their combined flash
usage.

## Build

```sh
python3 build.py build --release
```

The build produces:

- `ActuationBoardBootloader.bin`: the 32 KiB LaunchCore bootloader region.
- `ActuationBoard.launchcore.img`: the packaged, signed application for Slot A
  at `0x08008000` (vector table at `0x08008200`).
- `ActuationBoard.factory.bin`: bootloader, confirmed application, and initial
  metadata in one image for a blank board.

Flash the complete factory image by default:

```sh
python3 build.py flash --release --method stm32prog-cli
```

Use `--app-only` only when LaunchCore and valid metadata are already installed.

A factory flash (the default `--image factory`) also erases the board's
LaunchCore persistent store, so records from an older flash layout cannot
survive into the new image and block the store. It wipes the cached flight
state, boot identity, recovery floor, boot marker and the stored fill settings.
With `stm32prog-cli` and `st-flash` (1.8.0 or newer) only the store pages are
erased. `dfu` cannot erase a page range, so it mass-erases the whole chip
(including the OTA delta region) before writing the factory image. `st-util` and
`stlink-gdbserver` cannot erase and refuse unless you pass `--keep-persist`.
Pass `--keep-persist` to keep the store, or `--erase-persist` to erase it with
an app-only flash.

## OTA updates

This capacity-constrained board deliberately has no live full-image staging
slot. Normal OTA uses a reversible LaunchCore delta in the 24 KiB region at
`0x08078000`; complete images are accepted only by bootloader recovery.

Build an OTA package using the automatically retained previous packaged image
as the delta baseline:

```sh
python3 build.py build --release --ota
```

The resulting `ActuationBoard.seds` contains a delta when a suitable baseline
exists and the delta fits. If this is the first packaged build, or a delta is
not viable, the package uses LaunchCore full-image recovery instead. Use
`--ota-base /path/to/installed.launchcore.img` only to override the automatic
baseline.

The application listens on SEDSNet's P2P stream port `4510`. Messages are
little-endian: begin is `01 <patch-size:u32>`, each chunk is
`02 <offset:u32> <up-to-120-bytes>`, finish is `03`, abort is `04`, status is
`05`, and enter-recovery is `06`. Every response is 13 bytes containing
`opcode|0x80`, status, next expected offset, and the maximum patch size. Chunks
must be 8-byte aligned except for the last chunk. A successful finish reboots
and lets LaunchCore validate and apply the reversible delta; the application
confirms a healthy boot after five seconds.

For a full-image recovery, first send the enter-recovery command (or otherwise
force recovery), connect a 3.3 V serial adapter to UART4 PC10/PC11, and run:

```sh
python3 tools/launchcore_recover.py /dev/ttyUSB0 \
  build/Release_Script/ActuationBoard.launchcore.img
```

The bootloader runs LaunchCore's LCRP recovery core
(`bootloader/src/recovery_lcrp.c`, see LaunchCore's `docs/recovery_protocol.md`);
`Bootloader/recovery_transport.c` only supplies the UART4 byte link and a TIM2
millisecond clock. The link is 115200 8N1 with CRC-protected frames, strictly
sequential offsets and 256-byte bounded chunks (8-byte aligned except the
last). Recovery validates the complete packaged image (CRC32 and SHA-256)
and the image signature before marking slot A pending, clearing the recovery request and rebooting.

`tools/launchcore_recover.py` runs LaunchCore's own host tool from the commit
`CMakeLists.txt` pins (the configured build's fetched copy, `LAUNCHCORE_SOURCE`,
or a one-time export into `build/host-deps`), so host and bootloader always
match. It adds this board's slot-A base (`--slot-base 0x08008000`) so an image
linked for another address is refused before upload; the bootloader refuses it
again at the first chunk. All LaunchCore options work, for example `--info`,
`--abort`, `--chunk-size` and `--wait-for-bootloader`; see `--help`.

A transfer interrupted by a cable pull or reset is simply re-run: a partial
frame is dropped after one second, a new BEGIN restarts the install, and the
board stays in recovery until an image validates.

The bootloader enters recovery only when the application requested it or no
valid image exists. LaunchCore's optional post-reset listen window (300 ms on
every boot, for boards whose application no longer answers) is off; configure
with `-DACTUATOR_RECOVERY_LISTEN_WINDOW=ON` to build it in, then use
`--wait-for-bootloader 30` and reset the board.

## Network configuration

The board-owned SEDSNet v4 runtime schema is
[`config/sedsnet.json`](config/sedsnet.json). CMake copies it into the fetched
embedded crate before Cargo builds. Stable C IDs live in
[`Core/Inc/sedsnet_config.h`](Core/Inc/sedsnet_config.h).

The STM32G491 flash limit requires SEDSNet's optional cryptography provider to
remain disabled for this build. Payload compression is enabled: payloads at
least 30 bytes long are compressed when doing so reduces their wire size, and
the encoded packets remain compatible with other SEDSNet v4 endpoints.

## Tests

```sh
python3 build.py test
python3 build.py test --all --release
python3 build.py test --all --release --ultra-soak
```

Bridge networking is the default and is what qualification uses. Only on Docker
hosts that cannot create bridge interfaces, prefix the command with
`SEDS_FIRMWARE_SIM_DOCKER_NETWORK=host`; the linked GroundStation then needs
permission to bind port 443, or the network stage fails. The linked test requires GroundStation
to label all seven graph nodes, attribute real payload traffic to each board,
and correlate a routed valve command with its returned state ACK.

The linked test builds every peer with `SEDS_FIRMWARE_SIM_TEST=1`. The
FlightComputer26 peer builds into and boots from its `build/Release-SimTest`
(`FC_NETWORK_SIM_BUILD_SUBDIR` in `sim/run_full.py`): FC's `build.py` builds
simulator (throwaway-key) images only into `build/*-SimTest` folders and
refuses to flash or package one, so its `build/Release` never holds one.

`--ultra-soak` keeps the normal 16-second full-network test first, then adds a
separate 600,000 ms firmware-time fault/rejoin, command/ACK, and memory-leak
qualification. Commands must execute and return an ACK throughout the soak,
including its final interval.

Host tests exercise CAN fragmentation/reassembly and overflow behavior,
inter-thread queue saturation and shared state, output-driver safety behavior,
schema/ID consistency, dependency pins, and the LaunchCore memory map. The
cross-compiled firmware build additionally enforces application and bootloader
flash/RAM limits at link time. `--all` also builds the factory and OTA images,
runs the containerized board and memory simulations, and exercises linked
SEDSNet discovery, synchronization, and command/acknowledgement traffic.


## Regenerating with STM32CubeMX

Open the checked-in `.ioc` file and generate with the CMake toolchain. Keep user
code enabled. The `.ioc` is the source of truth for the ThreadX and USBX pool
sizes; unit tests compare those values with the generated Azure RTOS headers so
regeneration cannot silently shrink, grow, or repartition the pools.

The top-level CMake project is board-owned and reconnects generated STM32
sources with SEDSNet, LaunchCore, its generated linker scripts, persistence, and
the simulator probes. After generation, run
`python3 build.py test --full --release` before flashing or committing.

## Hardware watchdog

[Board watchdog configuration and validation](docs/watchdog.md). Build with
`./build.py build --release --watchdog`.
Watchdogs are enabled by default and require the matching bootloader.
Use `--no-watchdog` only for a diagnostic build.

## SEDSnet build configuration

Use `python3 build.py build --release --sedsnet-ref dev` to build the current
SEDSnet `dev` commit. The same option is accepted by `test` and `flash`.
Normal builds continue to select `main`. Each branch has its own source cache;
when the network is unavailable the last usable on-disk source is retained.
The selected revision is printed during configure. An explicit CMake source
override remains local and is never fetched or reset.

### Default TLSF and compact storage

```sh
python3 build.py build --release
```

This selects the latest compatible SEDSnet `main` commit and initializes a 2048-byte,
16-handle arena before the router starts. It uses the existing allocator
pool and leaves ThreadX scheduling unchanged. Compression stays disabled.
Use `--packet-store heap` to disable the arena, including in a previously enabled build cache.
Startup fails cleanly if the reservation does not fit; router retries reuse
the arena. With SEDSnet 4.1.3 or newer, a full optional arena retains an
already-owned heap payload without copying it; queue limits still apply.
The smaller reservation leaves more heap headroom for learned schemas and
reliable status delivery. For network-pressure comparison tests, use
`--allocator tlsf --packet-store heap`. This is an opt-in development build,
not hardware qualification.

`--allocator tlsf` selects the board-owned TLSF allocator for SEDSnet.
ThreadX scheduling and thread stacks retain their existing ownership. The defaults are `tlsf` and `compact`. Use `--allocator threadx --packet-store heap` for an explicit fallback.
TLSF coalesces adjacent free blocks; packet-arena compaction is a separate option.

CAN side frames now enter a bounded asynchronous ownership queue. A full
hardware FIFO retains the exact next fragment rather than partially rejecting
the logical frame. IRQ service performs no allocation or release; foreground
service reclaims completed buffers. Queued frames expire after one second,
with a 6 KiB byte cap and 48-packet cap, leaving 4 KiB allocator headroom.

The shared-CAN transport cache retains 32 templates so high-rate DAQ channels
do not continually displace the quiet peers needed for command acknowledgements.
Receive errors retain their last error code for passive diagnosis.
