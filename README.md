# kiln-host

An experimental port of Klipper's host software (klippy) from Python to
Rust, for the Flashforge AD5X running [Kiln OS](https://github.com/kilnos-labs/kiln-os).

**It is a test feature.** From the pre-release Kiln OS v1.2.0-rc2 on,
the image carries a kiln-host binary built from this source, for testers.
In Kiln OS v1.2.x it runs only after you switch it on
(`/data/ad5x/kiln-host.enable`). From the v1.3 test releases on
(v1.3.0-rc2), it is on by default on the AD5X; you can switch it off in
Settings > System > Rust Klipper host (test) or with `KILN_HOST_OFF`.
Either way, Kiln OS starts Python klippy instead whenever kiln-host can't
run your config and plugins, or fails.

This tree is exported from the bleeding-edge branch of Kiln OS at commit
99354e91. Kiln OS's v1.3 line builds its `/usr/bin/kiln-host` from
this source from v1.3.0-rc3 on: `rust/build.sh rust/kiln-host HOST_DIR`,
without features, 6360496 bytes, sha256
`93c40c58911489a1ee067982946283fcb0b6c240be6176afd4c7a30b28acef18`.

## What it is

Klipper has two halves: firmware on the printer's boards, and a host
program, klippy, that reads the config and the G-code, plans the moves
and sends commands to the boards. kiln-host replaces only the host
program, and only for one printer: the AD5X with Kiln OS's config. The
boards keep Klipper's firmware, and the safety checks in the firmware stay
where they are.

The aim is that nobody can tell the difference: the same bytes to the
boards, the same errors and log lines, the same answers to Moonraker,
Fluidd, Mainsail and HelixScreen, the same macros. Python klippy is the
reference for every test, and it stays on Kiln OS as the fallback.

## Status

kiln-host has run live on a real AD5X: it started with my full Kiln OS
config and plugins, HelixScreen and Fluidd connected to it, and it homed,
heated the bed and nozzle, ran the fans and did an IFS unload and load.
The first real print under kiln-host stopped in the print start, on a
command that wasn't ported then (the adaptive bed mesh). That command and
every other command and module the print paths of an AD5X reach (the
slicers' files, Fluidd, Mainsail, HelixScreen, Kiln's macros) are now
ported and checked against klippy. **Real test prints are what v1.2.0-rc2
is for.**

Kiln OS v1.2.2 adds a safe area for hand moves (jogs and console moves
stay in X/Y 0-220 and above the bed). kiln-host's port of it
(`ad5x_envelope`) is checked against klippy in batch mode, on x86-64 and
under qemu; it wasn't tested on its own on a printer.

Kiln OS v1.3 adds plugin API 1.22: plugins say which printers they are
for and what hardware they need, and on printers other than the AD5X a
plugin not made for them stays off until its owner confirms it. kiln-host
follows it (the plugin commands, the confirmations, the plugin list
written before each config read). This is checked against klippy in batch
mode, on x86-64 and under qemu, with oracle cases on a Creator 5 config;
it wasn't tested on its own on a printer.

This update follows the changes for Kiln OS v1.3.2-rc.1:

- `IFS_SPEED` sets the speeds of loads and unloads: `TUBE=`, `NOZZLE=` and
  `UNLOAD=` in mm/min, kept until `0` or `RESET=1`. Every load, unload, new
  spool and eject says its speeds in the console and whether they are
  standard, tuned or set by you.
- New spools, ejects and slots without a measured distance use the tuned
  speed too. A load or a new spool that fails at it goes on at the standard
  one. On Klipper firmware such a feed goes in steps of at most 10 mm, so it
  stops as close behind the toolhead sensor as before.
- A slot picked with `IFS_MAP_TOOL` before a print starts counts for that
  print, also when the IFS matches the other tools by color. It doesn't
  carry over to the print after it, nor to one continued after a power cut.
- `IFS_FEED LENGTH=` feeds no more than it says: on a tuned slot the fast
  part came on top of it.
- The console says at a print's start who purges at the color changes, and
  every purge at the box says its length and rounds.
- `RESUME_INTERRUPTED` reads lines without spaces (`G1X10Y5E1`). When a file
  prints through lines it can't read (someone's own macros) and has gone to
  another height since the saved state, the print can't be continued: it
  would start at the old height, in the part. A lift in the first second
  after the start sequence is noticed too.
- The nozzle guard (1.2.1) watches again after a homing that failed. It
  stayed off until Klipper was restarted.
- From Kiln OS's macros, without a change here: the part fan after a print
  (`KILN_END_FAN`), the longer retract at its end, and the cutter's
  calibration.
- `[ad5x_resume] home_all` (for delta printers) is refused when the config
  is read, so Python klippy runs there.

They are checked against klippy as below, but haven't run on a printer
yet.

The update before (bleeding-edge 5edb0ec7) followed the changes for Kiln
OS v1.3.1-rc9:

- The setup wizard's Z offset step runs `patch_clean_gcode` (in
  `[ad5x_setup]`) before every test patch after the first: on the AD5X a
  short purge and a wipe at the purge box, so a nozzle that oozed doesn't
  spoil the next patch. The height set with Closer and Away is kept.
- `BED_SOAK_CALIBRATE ESTIMATE=1` measures the Z offset with the load
  cells once the bed has settled. It shows the value and never sets it.
- Plugin API 1.31. Its additions are for printers with several toolheads,
  so only the number is new here.

They are checked against klippy as below, but haven't run on a printer
yet.

Before it (bleeding-edge af70bc84) came the changes for Kiln OS
v1.3.1-rc8:

- `RESUME_INTERRUPTED`: a Z offset step made in a pause is kept through a
  power cut. If the steps of that pause add up to more than 0.1 mm down,
  they are left out and a message says so, because the last few seconds of
  lines are printed again and the nozzle would press into them. The print
  can be continued after its heaters were turned off, at the nozzle and
  bed temperatures it had. A lift that a command makes just before the
  first layer no longer makes it start too high: a power cut in that
  moment can't be continued.
- An IFS unload that fails after the cut: the slot is no longer taken as
  loaded up to the nozzle. The next print loads it again, `RESUME` and
  `RESUME_INTERRUPTED` are refused until it is loaded (`FORCE=1` goes on
  anyway), and a restart doesn't forget it.
- With Flashforge's IFS firmware, the console says when the IFS is reset to
  try selecting a slot again.

They are checked against klippy as below, but haven't run on a printer
yet.

Before that (bleeding-edge fd02b42e) came the changes for Kiln OS
v1.3.1-rc7:

- The IFS picks the loaded slots by how different two colors look
  (distance in the Oklab color space, a wrong hue counting 1.5 times a
  wrong lightness), and gives different filaments a slot each where a
  close one is free: kiln-host PR #3 by Mariano Dupont.
  [docs/ifs-colour-matching.md](docs/ifs-colour-matching.md) has the rules.
- The IFS: a purge as long as the two colors need (`purge_by_color`, off
  until you set it). A new spool that was fed in too far is pulled back
  when it blocks another slot. Filament that jams while it is pulled back
  is noticed with the IFS on Klipper firmware too.
- `RESUME_INTERRUPTED` goes on at the color change itself after a power
  cut during one, and moves into the purge box along Y when the file had
  the nozzle there. A print can be continued again right after a lift that
  the file makes itself.
- From Kiln OS's config, without a change here: the faster bed mesh, and a
  Z offset step made in a pause that stays after `RESUME`.
- Plugin API 1.30. Its additions are for other printers and for Python
  modules that kiln-host doesn't run, so only the number is new here.
- No print starts while a step of the setup wizard is still running, and
  `IFS_LOAD` by hand is refused while a print runs.
- `FIRMWARE_RESTART` works again after an emergency stop just before a
  probe. `RESUME_INTERRUPTED` finds the right height after a lift right
  at the start of a print.

They are checked against klippy as below, but haven't run on a printer
yet.

Before it (bleeding-edge 88567208) came the changes for Kiln OS
v1.3.1-rc6:

- Continuing a print after a power cut: the state is also saved at every
  new layer, in a pause and when the bed mesh has changed the height. A
  height is offered only while the nozzle is known to be at it; while a
  pause or a colour change lifts or lowers the nozzle, the print is
  refused. `RESUME_INTERRUPTED` works out where the nozzle stopped on an
  uneven bed, keeps the print's tool map and the loaded slot, refuses
  without filament in the toolhead, and the continued print can always be
  paused.
- The IFS: filament that ends or stops halfway is noticed in a colour
  change, an old end left in the toolhead or a tube is pushed out or
  pulled back, also after a restart, a slot that ran out is loaded again,
  `RESUME` is refused with an empty toolhead, and unloading by hand is
  refused while a print runs.
- The setup wizard measures on a hot, settled bed, and the head leaves the
  purge box straight to the front.
- `IFS_MAP_TOOL` in the first lines of a print file counts in loaded mode;
  the automatic match could replace it a moment later (kiln-host PR #2 by
  Mariano Dupont, who printed with it on an AD5X).

They are checked against klippy as below, and with whole prints, power
cuts and restarts on simulated AD5X boards in real time. Apart from
PR #2 they haven't run on a printer yet.

Before it (bleeding-edge e7ced9cc) came the changes for Kiln OS
v1.3.1-rc5, all in the IFS:

- A spool changed while the printer was off: the loaded slot is no longer
  kept as loaded when the toolhead turns out to be empty after the start.
  With Flashforge's IFS firmware the new spool is then pre-fed, as after
  any other spool change.
- With Flashforge's IFS firmware, `printer.ifs.connected` turns false when
  the IFS leaves three status polls in a row unanswered while the printer
  is idle (its cable is out), and true again with the next answer.

They are checked against klippy as below, but haven't run on a printer
yet.

Before it (bleeding-edge bdec2d0d) came the changes for Kiln OS
v1.3.1-rc4:

- `BED_SOAK_CALIBRATE` cleans the nozzle at the purge box after homing,
  with the bed heater still off (Kiln OS PR #138 and kiln-host PR #1 by
  Mariano Dupont). `CLEAN=0` is for a nozzle that is clean already. Stop
  also works while the nozzle heats or cools and after the last probe
  round, and cancelling the print ends the calibration too.
- `RESUME_INTERRUPTED` gives the print its saved feed rate back as it is,
  not 60 times it (Kiln OS issue #137).
- The IFS: a loaded slot whose filament was pulled out by hand, of the
  toolhead and of the IFS, is no longer kept as loaded while the printer
  is idle, and the slot's next spool is pre-fed.

They are checked against klippy as below, but haven't run on a printer
yet.

Before that (bleeding-edge 751bc479) came the changes for Kiln OS
v1.3.1-rc2:

- `SAVE_CONFIG` and the setup wizard's last step wait for the queued
  moves before they read and write files (Klipper's own part and Kiln's).
- The power-loss resume point is removed in its writer thread at the end
  of a print, in order with the writes, not in the reactor.
- An interrupted print can't be continued any more once Z was homed or
  moved: `RESUME_INTERRUPTED` refuses and says why, also after a restart,
  and the IFS doesn't home the printer over such a print.
- The IFS: a colour change in the middle of a print is never taken for its
  first load (`_IFS_FIRST_LOADED`); a warning at the print start when
  neither the slicer nor the printer purges at colour changes.
- A warning for config sections Klipper ignores because of capitals in
  their names (`[Ifs]`).
- `temperature_host` reads its sensor file outside the reactor.
- Kiln's own plugins are known under github.com/kilnos-labs as well as
  github.com/djvalic, and the plugin list comes from
  kilnos-labs/kiln-catalog.

And before that (bleeding-edge 977eab87) came Kiln OS v1.3.0 and
the changes for v1.3.1-rc1:

- Klipper v0.14.0-17 as the reference: its chelper C, the webhooks
  subscription changes and the probe_accuracy module.
- Plugin API 1.23 to 1.29: the plugin manager's side of probe plugins
  and wizard steps from plugins (1.23), pause at a layer in Kiln's macros
  (1.24), the root update agent check on other printers, and 1.29's
  `provides` `"lanes"` and `IFS_FILE_FIRST_TOOL`. 1.29's several-tool
  modules are for the Creator 5, which doesn't run kiln-host.
- Add-on hardware: filament switch, motion and width sensors, NeoPixel,
  DotStar and PCA9533/PCA9632 LEDs, I2C and 1-wire temperature sensors,
  temperature_host and temperature_combined as heater sensors, ADXL345,
  LIS3DH, MPU-9250, ICM-20948 and BMI160 accelerometers (and LIS2DW on
  I2C), servo, BLTouch, safe_z_home, z_tilt, the eddy current probe
  (LDC1612) with temperature_probe drift compensation, z_thermal_adjust,
  the TMC2208, TMC2130, TMC5160 and TMC2240 drivers with sensorless
  homing, adc_scaled, ADS1x1x, SX1509 and static_pwm_clock.
- The IFS: a failed load pulls its lane back, a fault while waiting for
  the IFS to be ready, RESUME after a failed swap, the retract before the
  cut at every tool change of a print, the first colour change of a
  nopoop mode 2 print purging in full.
- Fewer reactor stalls: the print file read in 8 KiB chunks,
  save_variables' and ad5x_log's file writes outside the reactor.

All of it is checked against klippy in batch mode and with live
replays, on x86-64 and under qemu. On a printer: Kiln OS v1.3.1-rc1 with
this version runs on my AD5X and passed the install check (Klipper ready,
version, status and logs; nothing moves or heats in it). It hasn't
printed yet, and the add-on hardware wasn't tried on a printer.

Measured on the printer (2026-11-30):

- Memory: kiln-host 11 MB RSS during the first live run. Python klippy on
  the same printer, idle: 32 MB RSS (24 MB PSS).
- CPU: Python klippy idle uses about 9 % of one core (8.6 % measured over
  60 s). kiln-host used 52.9 s of CPU in the first 613 s of the live run
  (8.6 %), while homing, heating and swapping filament, so not idle. I
  haven't measured kiln-host idle on the printer yet, so I can't say yet
  whether it uses less CPU than klippy.
- Homing (G28, X, Y and Z): 18.8 s.
- Heaters: the nozzle at 150 °C and the bed at 60 °C held within 0.5 °C
  in the once-a-minute log samples.
- Startup: kiln-host loads the full Kiln OS config in 0.5 s (from the
  start of the process to the end of the config load).
- Size: the printer build is 6.3 MB (MIPS32r5, FP64, NaN2008).

Measured by the tests (details in [docs/TESTING.md](docs/TESTING.md)):

- The MCU messages are byte-identical to Python klippy's, on x86-64 and
  on the printer's MIPS build (under qemu). Float traces are bit-identical
  on x86-64 and within 3 ulp on MIPS, where the printer's math library
  rounds a few functions differently.
- 462 config cases give the same results as klippy.
- 462 Rust tests pass (`cargo test --workspace` with the test-harness
  features).
- 352 live replay scenarios match klippy's traces.
- 2668 of 2668 items of Kiln OS's own Python are covered (tested or
  justified).
- The oracle checks also run on the MIPS build under qemu.

Porting it found about 25 bugs in Kiln OS's own Python code. They are
fixed in [Kiln OS v1.1.0](https://github.com/kilnos-labs/kiln-os/releases/tag/v1.1.0),
and the port follows v1.1.0 and the new print start of v1.2.

In the first toolchain test, a small Rust module ran a CPU-bound loop 65x
faster than the same loop in Python on the printer (2.250 s vs 0.034 s,
same result). That is a toy loop, not kiln-host.

## Roadmap

- Stages 0 to 7: done. Talking to the boards, motion, config and G-code,
  the hardware modules the AD5X uses, macros, the API, and Kiln OS's own
  modules (IFS, nozzle guard, resume, setup wizard and the rest).
- Stage 8, plugins: done. Kiln OS plugins with klippy modules get native
  ports, each tied to the sha256 of the Python file it ports, so kiln-host
  refuses a changed plugin instead of running stale code (the Spoolman
  plugin and the nozzle guard so far). An opt-in boot switch starts
  kiln-host only when every enabled plugin can run on it, and falls back
  to Python klippy otherwise or if kiln-host fails, with the reason shown.
  Of the 10 plugins in Kiln OS's catalog, 6 run on kiln-host; Happy Hare
  and AFC stay on Python klippy, and FF_NFC and pushraker do until a later
  remote API lets Python plugins run beside kiln-host.
- Stage 9, the print path: in progress. Every command a print on an AD5X
  reaches is ported (adaptive bed mesh, TUNING_TOWER, STEPPER_BUZZ, the
  extruder commands and more), and so are the optional klippy modules
  for hardware an AD5X owner can add. Modules an AD5X can't use (delta
  printers, four Z motors, CAN, other boards' digipots, Klipper's LCD
  menu, load cells) are refused at load, which makes Kiln OS start
  Python klippy. Then kiln-host as an opt-in choice on the printer
  (v1.2.0-rc2), and 50 real test prints without a difference or a
  fallback.
- Stage 10: Kiln OS v1.2's new print start, checked end to end against
  klippy; later, use the spare CPU for print quality, each change proven
  by test prints.

After that, every Klipper update goes through the same oracle checks
before kiln-host follows it.

Around Moonraker: [kiln-metadata](https://github.com/kilnos-labs/kiln-metadata),
Moonraker's G-code metadata reader and Kiln's 3MF unpacker in Rust, is
also in v1.2.0-rc2. Moonraker itself stays Python; no full port.

## Building

The workspace is in `rust/`. On a normal Linux PC:

    cd rust
    cargo build --release
    cargo test --workspace
    cargo test --workspace --features kiln-host/test-harness,kiln-config/test-harness

`rust/rust-toolchain.toml` pins the nightly toolchain (rustup installs
it), `Cargo.lock` pins every crate. The build needs gcc for Klipper's
chelper C, vendored in `rust/kiln-chelper/vendor/klipper`. `kilnfast`
(a stage 0 toolchain check) needs Python 3 for PyO3.

For the printer: `rust/build.sh rust/kiln-host HOST_DIR`, where HOST_DIR is
a Buildroot `output/host` with the `mipsel-buildroot-linux-gnu` cross
compiler and sysroot of Kiln OS (MIPS32r5, FP64, NaN2008 glibc). The target
spec is `rust/targets/mipsel-kiln-linux-gnu.json`; Rust's own
mipsel-unknown-linux-gnu is MIPS32r2 with legacy NaNs and doesn't link with
the printer's libraries. The release profile has `trim-paths = "all"`, so
the binary doesn't depend on where the tree is.

## License

GPL-3.0 (`LICENSE`), as Klipper. Klipper is by Kevin O'Connor and
contributors, licensed under the GNU GPLv3; kiln-host is a port of its
host code and builds Klipper's own chelper C. Parts are ported from Jinja2
and from CPython's standard library; their notices and the other
third-party code are in [THIRD-PARTY.md](THIRD-PARTY.md).
