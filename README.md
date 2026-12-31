<h1 align="center"><b>gpsctl-rs 3.1.7</b></h1>

A Rust port of [gpsctl](https://github.com/philrandal/gpsctl), a utility for configuring and querying u-blox GPS
receivers from a Raspberry Pi (or any Linux host) over a serial port. It has the same options, configuration file,
output, JSON and exit status as release 3.1.7 of the C program, and uses only the Rust standard library (no crates).

## What is gpsctl?
*gpsctl* is a utility for Raspberry Pi computers using a u-blox GPS board. The original author's rig was a
[Raspberry Pi 3 Model B](https://www.raspberrypi.org/products/raspberry-pi-3-model-b/) with a
[Uputronics GPS board](https://store.uputronics.com/index.php?route=product/product&product*id=81), which uses a
[u-blox MAX-M8Q](https://www.u-blox.com/en/product/max-m8-series) module. Some functions work with any GPS that
streams NMEA data to a Linux serial port; most are specific to u-blox receivers and use their UBX protocol.

Configuring a u-blox GPS from Linux is a frustrating exercise, and support for the UBX protocol is minimal. *gpsctl*
was written to make a [stratum 1 NTP server](https://www.endruntechnologies.com/stratum1.htm) practical: it sets
the receiver up for accurate timing (stationary mode, the satellite systems you want, ZDA output, time pulse
settings) and saves the result.

## Which receivers?
gpsctl is written and tested for the u-blox 8 (M8) generation, which reports a UBX protocol version up to 23 (the
author's module reports 18). Newer generations (u-blox 9 and later, protocol 27 and up) are configured with a different,
key-based interface that gpsctl does not use, so some of its settings may not apply to them. If a newer receiver is
detected, gpsctl says so on stderr before it queries the version or changes the satellites or timing configuration, and
carries on. The restriction on using BeiDou and GLONASS together (see "Configuration file") is a limit of the M8, not of
newer receivers; gpsctl does not yet know how to lift it for them.

## What does it do?
Functions that work for any GPS streaming NMEA over a serial port:
* Echoes NMEA data to stdout.
* Infers the GPS's baud rate from the stream of NMEA data.

Functions specific to u-blox GPS hardware:
* Configures the baud rate that the receiver uses (and the host's).
* Configures whether the receiver transmits NMEA data, and which NMEA sentences and version.
* Infers the baud rate using the UBX protocol. It first listens, sending nothing, for the receiver's own NMEA (a
  u-blox that sees more than 100 frame errors switches its UART receiver off for minutes, and polls sent at a wrong
  baud rate cause them), and polls only at the rate where NMEA is heard.
* Configures the satellite systems (GPS, SBAS, Galileo, BeiDou, GLONASS, QZSS, IMES). After a change with Galileo
  enabled it saves the configuration and restarts the receiver, as u-blox requires.
* Queries position, time, version, configuration and satellite information, as plain English or JSON.  `-Q fix` also
  reports the time pulse: the quantization error of the next edge, the time base, and whether UTC parameters are available.
* Configures the receiver for maximum timing accuracy (`--configure_for_timing`): satellites, navigation engine,
  time pulse, NMEA sentences, all from the configuration file.
* Checks that the receiver is set up for timing and has a good time (`--check_timing`): its settings against the
  configuration file, a valid fix and time, the time accuracy, and the time pulse's time base.
* Saves the configuration to battery-backed RAM, and to flash, EEPROM and SPI flash if the module has them.
* Resets the receiver, or restores its factory defaults (`--factory_reset=yes`).

Not included: the C program's old PPS-pin test (`--test`), which relied on the unsupported wiringPi library and no
longer exists in the C program either. To check that a PPS signal is arriving, use `ppstest /dev/pps0` or look at
the sources in `chronyc sources` / `ntpq -p`.

## Building

```
./build.sh                 # builds dist/gpsctl-aarch64-unknown-linux-gnu (a 64-bit Raspberry Pi binary)
RUN_TESTS=1 ./build.sh     # runs the test suite on the build machine first
TARGET=x86_64-unknown-linux-gnu ./build.sh    # another target, e.g. for testing on a PC
```

On a 64-bit Raspberry Pi (aarch64) this is a plain native build. On any other machine it cross-compiles to
aarch64. Copy the resulting file to the Pi and run it as `gpsctl` (`gpsctl --help` lists the options).

### Prerequisites (Debian, Ubuntu, Raspberry Pi OS and other Debian variants)

All variants: a C linker driver and the Rust toolchain. Use `rustup` rather than Debian's `rustc` package,
which can be too old (the code is edition 2021 and was built with Rust 1.97; the minimum version has not been
determined).

```
sudo apt update
sudo apt install build-essential curl ca-certificates file
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
. "$HOME/.cargo/env"
```

**Building on the Raspberry Pi itself** (64-bit Raspberry Pi OS, `uname -m` shows `aarch64`): the above is all
you need, then `./build.sh`. A 32-bit Raspberry Pi OS is not supported by `build.sh`'s default; use
`TARGET=armv7-unknown-linux-gnueabihf ./build.sh` on the Pi (not tried).

**Cross-compiling from an x86-64 Debian/Ubuntu machine** additionally needs the aarch64 cross linker; the
script adds the Rust target (`rustup target add aarch64-unknown-linux-gnu`) for you:

```
sudo apt install gcc-aarch64-linux-gnu
```

`.cargo/config.toml` already tells Cargo to link with `aarch64-linux-gnu-gcc`. The binary is dynamically linked
against glibc, so build on a Debian release no newer than the one on the Pi (or build on the Pi).

The cross-compile path has not been run yet; the native build and the tests have (on x86-64 Linux).

### Optional, for the test tooling in `c-golden/`

`python3` and `gcc` (both in `build-essential`/`python3`), plus a checkout of the C
[gpsctl](https://github.com/philrandal/gpsctl) repository: the golden-data generators compile its real
`ublox.c`, and `c-golden/compare_cli.py <C gpsctl> <Rust gpsctl>` runs both programs against a fake receiver and
compares them. `cargo test` itself needs none of this (the golden files are included in the repository).

## Running

- Needs `stty` (coreutils, always present on Debian) to set the serial line.
- The user must be allowed to open the port: `sudo usermod -aG dialout $USER` (then log in again), or use `sudo`.
- Stop anything else using the port first (`sudo systemctl stop gpsd gpsd.socket`). A running gpsd answers the
  autobaud polls itself and gives a false result, so, like the C program, gpsctl refuses a port that another
  process holds (`--shared_port` overrides this).
- Configuration is read from `/etc/gpsctl.conf` (see "Configuration file" below); `-c` or the environment variable
  `GPSCTL_CONF=/path` names a different file, as in the C program.
- `GPSCTL_TRACE=1` prints every byte sent to and received from the serial port, with times, to stderr (for finding
  out what really happens on the port).
- Run it by explicit path (`./gpsctl`) until you have installed it, in case another copy is earlier in `PATH`.
- Install: `sudo install -m 755 dist/gpsctl-aarch64-unknown-linux-gnu /usr/local/bin/gpsctl`.

### Start-up at boot
`etc/systemd/system/ublox-init.service` runs gpsctl (up to three times, 15 seconds apart) before chrony and gpsd start,
with `PARAMS` taken from `/etc/default/gpsctl` (an example is in `etc/default/gpsctl`).

## A stratum 1 server with chrony and gpsd
`etc/` holds a working set of files for a Raspberry Pi stratum 1 NTP server: a u-blox M8 on `/dev/ttyAMA0` with its
PPS signal on `/dev/pps-gps`, gpsd reading both, and chrony as the time daemon.  They have been run on a Raspberry Pi 5
with Raspberry Pi OS (NetworkManager); other setups may need adjusting.

| file | install to | what it does |
|---|---|---|
| `etc/systemd/system/ublox-init.service` | `/etc/systemd/system/` | runs gpsctl at boot, before chrony and gpsd, with options from `/etc/default/gpsctl`, then checks the timing setup and logs the result (`journalctl -u ublox-init`) |
| `etc/systemd/system/chrony.service.d/wait-for-network.conf` | `/etc/systemd/system/chrony.service.d/` | starts chrony after `network-online.target` |
| `etc/systemd/system/chrony.service.d/cpu.conf` | `/etc/systemd/system/chrony.service.d/` | keeps chrony on CPU 0 |
| `etc/systemd/system/gpsd.service.d/override.conf` | `/etc/systemd/system/gpsd.service.d/` | starts gpsd after chrony, and restarts it whenever chrony restarts |
| `etc/systemd/system/ntp-hw-tune.service` | `/etc/systemd/system/` | sets the CPU governor to `performance`, tries to turn EEE off on `eth0` with `ethtool` (ignored where the driver does not offer that, as on the Pi 5, which needs `dtparam=eee=off` instead: see below) and, on a Pi 5, keeps the RP1's PCIe link out of its L1 low-power state (see below) |
| `etc/udev/rules.d/10-pps-gps.rules` | `/etc/udev/rules.d/` | names the GPIO PPS device `/dev/pps-gps`, which `chrony.conf` reads |
| `etc/chrony/chrony.conf` | `/etc/chrony/chrony.conf` | chrony configuration for the GPS and PPS sources |
| `etc/chrony/chrony.tempcomp` | `/etc/chrony/chrony.tempcomp` | optional temperature-compensation table for the `tempcomp` line in `chrony.conf` (hardware dependent, see below) |
| `etc/gpsctl.conf` | `/etc/gpsctl.conf` | the receiver settings gpsctl applies at boot and checks against (the variants `gpsctl.conf.default`, `.loose` and `.ublox` are alternatives) |
| `etc/default/gpsctl` | `/etc/default/gpsctl` | commented-out examples of the options the units pass to gpsctl (`PARAMS`), to the boot check (`CHECK_PARAMS`) and to gpsfeed (`FEED_PARAMS`); the units' own defaults apply until you uncomment one |
| `etc/default/gpsd` | `/etc/default/gpsd` | gpsd's devices (`/dev/ttyAMA0` and `/dev/pps-gps`) and options |
| `etc/systemd/system/gpsfeed.service` | `/etc/systemd/system/` | optional: runs `gpsfeed` in place of gpsd (see below) |

Boot order is `ublox-init`, then `chrony`, then `gpsd`.  gpsd must start after chrony because it connects to the SOCK
refclock socket that chrony creates, and `PartOf=chrony.service` makes systemd restart gpsd whenever chrony is restarted
so that it reconnects to the new socket.  `After=network-online.target` only waits if a wait-online service is
enabled (`NetworkManager-wait-online` on Raspberry Pi OS, or `systemd-networkd-wait-online`).

**The shipped `gpsctl.conf` turns NMEA off**, which suits `gpsfeed` with `source = ubx`.  gpsd is run read-only, so it
cannot ask for UBX messages itself: to use gpsd, set `enabled = true` under `[NMEA]` before installing.

To install:

    sudo cp etc/systemd/system/*.service /etc/systemd/system/
    sudo cp -r etc/systemd/system/*.service.d /etc/systemd/system/
    sudo cp etc/udev/rules.d/10-pps-gps.rules /etc/udev/rules.d/
    sudo cp etc/chrony/chrony.conf /etc/chrony/chrony.conf
    sudo cp etc/gpsctl.conf /etc/gpsctl.conf
    sudo cp etc/default/gpsctl etc/default/gpsd /etc/default/
    sudo systemctl daemon-reload
    sudo systemctl enable ublox-init ntp-hw-tune
    sudo reboot

`ntp-hw-tune` needs `ethtool` installed.  `etc/default/gpsd` runs gpsd with
`--nowait --badtime --readonly --speed 115200 /dev/ttyAMA0 /dev/pps-gps`; it replaces the file the gpsd package installs.

### How `chrony.conf` is arranged
* Two refclocks: the time that `gpsfeed` or gpsd passes over `/var/run/chrony.clk.ttyAMA0.sock` (`refid GPS`, `noselect`) only
  gives the second; the PPS edge, which chrony reads itself from `/dev/pps-gps` (`refid PPS`, `lock GPS`, `prefer`), gives
  the precision.
* The receiver gives 8 pulses a second (`Locked pulse period = 125000` and `Locked pulse length = 62500` in
  `gpsctl.conf`, `rate 8 dpoll -3` in `chrony.conf`; change them together).  chrony only accepts a pulse if the GPS
  source is good to 0.4 of the pulse interval, hence `precision 1e-2` on that line, and `maxlockage 16` lets a pulse
  pair with a GPS sample up to 2 seconds old.
* The PPS source uses `filter 32 minsamples 8 maxsamples 24`: at `poll 2` the thirty-two pulses of each poll are median
  filtered, chrony waits for eight measurements before its first update, and the regression window is capped at 24.
* Network servers stay in the configuration as a cross-check.  `trust` is deliberately not set on the PPS source:
  with it, chrony excludes the network servers (they show as `^?`) instead of just not combining them (`^-`).
* `local stratum 10` keeps the server answering if neither GPS nor network is available.
* `leapseclist /usr/share/zoneinfo/leap-seconds.list` supplies leap seconds.  `leapsectz right/UTC` is not used
  because chrony rejected that zone on Raspberry Pi OS ("failed leap second check").  The list comes with the
  `tzdata` package, so normal upgrades keep it current.
* `hwtimestamp`, `lock_all` and `sched_priority 10` reduce timing jitter on a lightly loaded machine.

**Temperature compensation is optional, hardware dependent, and probably not worth it.**  `etc/chrony/chrony.tempcomp` maps
the SoC temperature (millidegrees, from `/sys/class/thermal/thermal_zone0/temp`) to the oscillator's frequency in ppm.  It
was measured on one Raspberry Pi 5 only (stress-ng runs on 1, 2 and 3 CPUs to sweep the temperature, logged overnight in
an unheated room with outdoor temperatures of about -2 C) and was not tested on any other board; another board's
oscillator, and even another unit of the same model, will behave differently.  **The author's limited testing has shown no
real benefit**, so the `tempcomp` line in `chrony.conf` is commented out.  There are reasons not to expect much.  That
sensor reads the temperature of the SoC die, not of the crystal next to it, so a CPU load spike (NTP traffic, say) moves
the reading while the crystal lags behind, and the table then applies a correction the oscillator does not need; only a
steady load, or a separate sensor beside the oscillator, avoids that.  And with a PPS source chrony already tracks the
frequency drift itself, so any benefit would mostly be in holdover, when the GPS is lost.  To try it anyway, copy the
table to `/etc/chrony/`, uncomment the line, add `tempcomp` to the `log` line and restart chrony.  Check the sign and
effect by watching the PPS `Frequency` column in `chronyc sourcestats`: with a good table it stays near zero as the
board warms and cools.  For another board, record the frequency at several temperatures and write your own table.

**Kernel command line (optional).**  The author appends `nohz=off cpuidle.off=1` to the end of the single line in
`/boot/firmware/cmdline.txt` and reboots (the file stays one line, so add a space and no newline).  `nohz=off` keeps the
timer tick running while the CPU is idle, and `cpuidle.off=1` stops the CPU entering idle states, both to shorten and
steady the latency of the PPS interrupt.  They cost a little power and heat, which also moves the oscillator's frequency
slightly.  Only tried on a Raspberry Pi 5, and their benefit has not been measured separately.  After the reboot,
`cat /proc/cmdline` should end with `nohz=off cpuidle.off=1`.

**Energy Efficient Ethernet on a Raspberry Pi 5 (optional).**  EEE lets the Ethernet link drop into a low-power state, which
can add latency to packets, so a time server is better without it.  The Pi 5's driver does not offer EEE control through
`ethtool` (`ethtool --show-eee eth0` says "EEE status: not supported"), so the `ethtool` line in `ntp-hw-tune.service`
does nothing there; it stays for boards whose driver supports it.  Raspberry Pi's overlay documentation lists an `eee`
parameter for the Pi 4 and Pi 5 (default on): add `dtparam=eee=off` to `/boot/firmware/config.txt` and reboot.  Newer
kernels may add `ethtool` support for the Pi 5.

**PPS input on a 64-bit Raspberry Pi.**  The receiver's time pulse (TIMEPULSE) output goes to GPIO 18 (pin 12 on the header),
and the kernel's `pps-gpio` driver turns it into a `/dev/ppsN` device (usually `/dev/pps0`, but the number
is not fixed), which chrony reads as `/dev/pps-gps`.  Put the overlay in
`/boot/firmware/config.txt` and reboot.  Model filters keep one entry per board, so the same SD card can move between
the 64-bit boards:

    # Raspberry Pi 5: the RP1-specific PPS overlay
    [pi5]
    dtoverlay=pps-rp1,pin=18

    # Pi Zero 2 W, Pi 3 and Pi 4 (including the 400 and the compute modules): the generic overlay
    [pi02]
    dtoverlay=pps-gpio,gpiopin=18
    [pi3]
    dtoverlay=pps-gpio,gpiopin=18
    [pi4]
    dtoverlay=pps-gpio,gpiopin=18

    # Back to the settings that apply to all hardware
    [all]

18 is the default pin for both overlays.  `pps-rp1` adds a Schmitt trigger input (`schmitt-trigger`), pull resistor flags
and an optional echo output (`echo`, `echo-pin`, `echo-ms`) that re-emits each pulse, handy for measuring the delay with
an oscilloscope.  Check with `sudo ppstest /dev/pps-gps` (from the `pps-tools` package): it should show one assert per
second.  The filters and parameter names come from Raspberry Pi's documentation (the `config.txt` page and
`/boot/firmware/overlays/README` on the Pi); only `pps-rp1,pin=18` has been run by the author, so the `pps-gpio` entries
are untested.

**Systematic PPS delay on a Raspberry Pi 5.**  The kernel timestamps each PPS edge a few microseconds after it reaches the
pin, mostly because the RP1 chip sleeps between pulses.  chrony cannot see this: its offsets are relative to the stamped
edges, so a constant delay never shows up, and it is small beside network jitter.  [Measuring systematic PPS bias on the
Raspberry Pi 5](https://satpulse.net/2026/09/06/measuring-systematic-pps-bias-on-the-raspberry-pi-5.html) measures it
(about 11.7 µs, or about 6.2 µs with the RP1's L1 power state disabled), describes how to disable that state and how to
compensate with the `offset` option on the chrony `refclock PPS` line, and provides the `ppsbias` tool for measuring it
in software.  `ntp-hw-tune.service` writes 0 to the RP1's `l1_aspm` file at boot, so the link stays awake (a small increase
in power use); a board without that device is left alone.  On the author's board that took `ppsbias` from about 8.5 µs to
about 3.0 to 3.2 µs, while chrony's own statistics showed no difference in jitter, as expected, since chrony cannot see a
constant delay.  An `offset` is not part of the shipped files, because the delay depends on the board, kernel and load.

**Temperature and the fan on a Raspberry Pi 5 (optional).**  The oscillator's frequency follows the board temperature: on the
author's board it rose about 0.115 ppm per °C between 45 and 50 °C, and chrony's offsets were largest just after the
temperature moved.  The default fan curve starts the fan at 50 °C (`fan_temp0` 50000) and stops it about 5 °C lower
(`fan_temp0_hyst` 5000), so an idle server's temperature swings by about 4 °C over and over.  A steady temperature suits a
time server better than a low one.  One way to get it is to raise the first threshold above where the board settles,
so the fan stays off in normal use and remains as a safety net, for example:

    [pi5]
    dtparam=fan_temp0=65000

Watch the temperature (`/sys/class/thermal/thermal_zone0/temp`, in millidegrees) to check that it settles below the
threshold.  If it does not, the alternative is a fan that runs all the time at low speed, for example
`dtparam=fan_temp0=35000` with `dtparam=fan_temp0_speed=75`.  The fan parameters are in the base `dtparam` section of
`/boot/firmware/overlays/README`.  The fan settings have not been tested.

A healthy `chronyc sources` shows the PPS source selected (`#*`) with an offset of a few hundred nanoseconds or
less, and the network servers as `^-`.

### gpsfeed: feeding chrony without gpsd
`gpsfeed` (the Rust twin of the C program of the same name, `src/gpsfeed.rs` and `src/bin/gpsfeed.rs`) is an optional, experimental program that does gpsd's one job in this setup: it tells chrony which second each
PPS pulse belongs to.  It reads the receiver's time messages and writes a sample to the same chrony SOCK refclock socket
that gpsd uses, so gpsd can be left out.  chrony still reads the PPS signal itself, and `chrony.conf` does not change
(keep the `refclock SOCK ... refid GPS ... noselect` line and the PPS line with `lock GPS`).  It reads `/etc/gpsctl.conf`
and, apart from the port, uses a new section:

    [gpsfeed]
    # must match the path in chrony.conf's "refclock SOCK" line (this is the default)
    socket = /var/run/chrony.clk.ttyAMA0.sock
    # nmea (default): time from NMEA ZDA, or RMC if no ZDA arrives for 3 s; both need a valid fix (RMC status A).
    # ubx: time and fix from UBX-NAV-PVT, which gpsfeed asks the receiver to send once a second, so every NMEA
    # sentence can be off
    source = ubx
    # send the leap-second indicator (UBX-NAV-TIMELS, polled every 30 s)
    leap = yes
    # a pseudo-terminal for gpsctl -Q while gpsfeed runs (see "Querying the receiver while gpsfeed runs" below)
    query port = /run/gpsfeed.tty
    # who may use it (default: the group of the receiver's own port)
    #query group = dialout

* The sample is the arrival time and the difference between it and the receiver's UTC time.  chrony only needs the second
  to be right (within half a second), so the few-millisecond jitter of a serial read does not matter, but the delay does
  show up in the `GPS` line of `chronyc sources`; on the author's Pi 5 it is about 45 ms with either source, against the
  41.5 ms `offset` that was set for gpsd, so the `GPS` line reads about +4 ms.  The `offset` option can be changed to match.
* With `-a`, gpsfeed listens at `-B` first and, if no valid NMEA sentence or UBX frame comes through, at the other
  standard rates between `autobaud minimum` and `autobaud maximum` in `[gpsctl]` (the keys gpsctl uses), highest first,
  1.5 s each.  It listens: a request sent at a wrong rate causes frame errors, and after about 100 the receiver switches
  its UART receiver off for minutes.  The one exception is at the start with `source = ubx`, when the receiver may have
  NMEA off and say nothing until asked: one read-only poll is sent at the first rate.  The search also runs when bytes
  keep arriving but none of it has been valid for 10 s (a receiver that was reset comes back at 9600), at most once a
  minute.  Valid messages without a fix are not a rate problem and start no search.  gpsfeed then follows the receiver
  to the rate it found and does not set it back: that is `ublox-init`'s job at the next boot.  Without `-a`, garbled
  data is reported once ("wrong baud rate? (see -a)"), and its own requests (the leap poll, the NAV-PVT request) are not
  sent while the data is garbled.
* With `source = ubx`, gpsfeed leaves the receiver's NAV-PVT setting as it found it.  Before it enables NAV-PVT it asks the
  receiver for the message's rate on the port it uses (UART1; USB for a `ttyACM` device), and on a clean exit (SIGTERM or
  SIGINT, so `systemctl stop gpsfeed`) it puts the rate back: off if it was off, the old rate if it was on at another
  rate, nothing if it was already once a second.  If the receiver does not answer the question, gpsfeed enables NAV-PVT
  anyway and leaves it on at exit.  The setting is only held in the receiver's RAM, but a `gpsctl --save_config` run while
  gpsfeed was running would otherwise have saved it.  After `kill -9`, a crash or a lost port nothing is put back (a
  receiver reset clears it).  `-v` says what it found and what it did.
* Nothing is sent without a valid fix.  If no sample has been sent for 10 s, it says so once (for example when RMC
  has been turned off in `gpsctl.conf`; ZDA is optional).  If the port hangs up it is reopened every 2 s.  If chrony is restarted it
  reports that sending failed, once, and carries on when the socket is back.
* `-v` prints each sample, `-vv` also the leap data from the receiver and bad checksums.  `-B` is the baud rate (a standard one; anything else is refused) (default:
  `baud rate` in `gpsctl.conf`, else 115200), `-a` finds the receiver's rate (see the next point; the unit uses `-a`), `-c` another config file (default `$GPSCTL_CONF`, else `/etc/gpsctl.conf`), `--validate[=file]` checks the config file as gpsfeed reads it (its own `[gpsfeed]` entries and the few `[gpsctl]` ones it uses, with typos, repeats and bad values anywhere in the file) and exits without touching the receiver (see `gpsctl --validate`), `-s` another socket,
  `-q` the query port (below), `-V` prints the version and build details (the same four lines as `gpsctl -V`) and `-h` or `--help` lists the options;
  every option also has a long form (`--baud`, `--config`, `--query-port`, `--socket`, `--verbose`, `--version`, `--help`).
* It must run as root: chrony's socket is `root:root` with mode 0755.  It catches SIGTERM and SIGINT and exits cleanly (removing the query port's link).
* The C program was run by hand on a Raspberry Pi 5 with a u-blox M8Q (NMEA source, then UBX source); this Rust build has only run against fake receivers, where it matches the C program.  On the C program: chrony kept the PPS source selected
  (`#*`) with the `GPS` source reachable, restarting chrony for a few seconds was recovered, and the receiver answered the
  leap query (18 s, no leap second pending).  Not yet run: the systemd unit, a long run, a leap second, unplugging a real
  port, and RMC as the time source on a real receiver.
* The sample's leap field is 1 (insert) or 2 (delete) only when the receiver says a leap second is due within 24 hours;
  chrony may ignore it from a `noselect` source, and `leapseclist` in `chrony.conf` still applies either way.

To use it instead of gpsd (`gpsfeed.service` stops gpsd when it starts):

        cargo build --release --bin gpsfeed        # or ./build.sh, which builds both programs into dist/
    sudo cp target/release/gpsfeed /usr/local/bin/
    sudo cp etc/systemd/system/gpsfeed.service /etc/systemd/system/
    sudo systemctl daemon-reload
    sudo systemctl disable --now gpsd.socket gpsd
    sudo systemctl enable --now gpsfeed

`ublox-init` still runs first and configures the receiver as before.  To go back, `sudo systemctl disable --now gpsfeed`
and re-enable `gpsd` (and `gpsd.socket`).

#### Querying the receiver while gpsfeed runs
gpsfeed holds the receiver's serial port, so `gpsctl` cannot open it while gpsfeed runs (it refuses, naming the process).
With `query port = /run/gpsfeed.tty` in `[gpsfeed]` (or `gpsfeed -q /run/gpsfeed.tty`), gpsfeed also makes a pseudo-terminal
there, and `gpsctl -Q` uses it:

    gpsctl -Q fix           # the five query types all work: fix, satellites, hardware, config, version
    gpsctl -vv -Q config    # -vv says "Using gpsfeed's query port ..."

* When no `-p` is given and the query port exists and can be opened, `gpsctl` uses it and never touches the receiver's own port:
  `-Q`, `-e` (echo, which only reads) and `--check_timing` go through it; the baud options (`-a -b -B -M -X -s`) are ignored with a warning when a query goes
  with them (alone they are refused); and everything that would change the receiver (`-n --save_config
  --reset --factory_reset --configure_for_timing --satellites`) is refused, with a message that says to stop gpsfeed
  (`sudo systemctl stop gpsfeed`) or to give `-p /dev/ttyAMA0`.  An explicit `-p` goes to that port as always, so `ublox-init` at boot,
  before gpsfeed has started and before its port exists, is unchanged.  If the query port cannot be opened (a stale link left by a
  crash, or no permission), gpsctl says so on stderr and uses the receiver's own port.
* gpsfeed sets `TIOCEXCL` on the receiver's port, so another program run as an ordinary user that opens it gets "Device or resource busy"
  (as with gpsd); gpsctl's own check for another process holding the port can only see other users' processes when run as root.
* Only read-only requests get through: UBX polls (NAV, MON, TIM and CFG requests, which change nothing).  Anything else
  (a setting, a save, a reset, a baud rate change) is refused with a NAK, so `gpsctl -p /run/gpsfeed.tty --save_config` says
  `received NAK (gpsfeed query port: only polls are allowed (refused 06-09))`.  Bytes that are not a valid UBX message are dropped.
  `gpsctl --reset`, `--factory_reset` and the restart after a GNSS change listen for 0.2 s after sending, so that a refusal is
  reported: a real receiver never acknowledges a reset, and the 0.2 s is added to those commands.
* The port is `root:` the group of the receiver's own port (so whoever can use `/dev/ttyAMA0` can query), mode 0660;
  `query group` in `[gpsfeed]` names another group.  gpsctl only accepts a query port that is a pty owned by root.
* While nobody has the port open gpsfeed ignores it, and it keeps feeding chrony during a query. Queries are not
  answered while the receiver's port is down or garbled (gpsctl times out). Only one gpsctl uses the port at a time:
  another waits up to 5 s for its turn, then gives up with a "still in use" error. A `gpsctl -e` with no time limit
  holds the port until it is stopped, so queries (and a status page that makes them) fail meanwhile. gpsfeed removes the
  link when it stops on SIGTERM or SIGINT; after a kill -9 the link is stale, and gpsctl finds the pty gone and uses the
  receiver's own port; gpsfeed makes the link afresh at its next start. The C program's query port was tried on a
  Raspberry Pi 5 with an M8Q (all five queries, a refused `--save_config`, `chronyc tracking` stayed at PPS with
  sub-microsecond offsets); the Rust one has only run against a fake receiver.

### A web status page

[gpsstatus](https://github.com/philrandal/gpsstatus) is a separate project: a small web page showing whether a
chrony, gpsfeed and gpsctl time server is healthy, with graphs and a sky view. It reads the receiver through
gpsfeed's query port.

### Keeping the CPU temperature steady (ntpheat, optional)

The frequency of the Pi's crystal changes with its temperature.  `ntpheat.py` does just enough busy work to hold the CPU
at a set temperature, so that it moves less.  A controller adjusts the share of the time its workers are busy, once a
second.  It is adapted from `contrib/ntpheat` in [NTPsec](https://github.com/ntpsec/ntpsec)
(BSD 2-Clause).  It needs `python3`, and nothing else here depends on it.

    sudo install -m 755 usr/local/bin/ntpheat.py /usr/local/bin/
    sudo cp etc/systemd/system/ntpheat.service /etc/systemd/system/
    sudo systemctl daemon-reload
    sudo systemctl enable --now ntpheat

* The unit holds 57 °C (`-t 57`).  Choose a temperature a few degrees above what your Pi settles at without it: it can
  only add heat, so below that it does nothing.  Check with `cat /sys/class/thermal/thermal_zone0/temp` (thousandths of
  a degree), then change `-t` with `sudo systemctl edit --full ntpheat`.
* It runs 3 workers on CPUs 1 to 3 at the lowest priority (`-c`, `--cpus`), leaving CPU 0 to chrony, which
  `chrony.service.d/cpu.conf` pins there.
* Every 10 minutes (`--log`) it logs the temperature and the share of time busy: `journalctl -u ntpheat`.  A share near
  0% or 100% means the temperature is out of its reach.  `ntpheat.py --monitor` logs the temperature without heating.
* It costs power and runs the Pi warmer.
* Measured on the author's Pi 5 (idle 48 °C): holding a temperature, with an earlier on/off version, took PPS jitter
  from about 400 ns to about 285 ns.  Later, with 4 pulses a second, this controller gave about 90 ns against the on/off
  version's 160 ns, holding the temperature equally steadily.  Your case, cooling and room will give different figures.

## Usage

    Options for gpsctl:

    -V, --version               display the version of this program
    -U, --usage                 display a short description of this program's usage
    -?, --help                  display this help message
    -v, --verbose               get verbose messages (may repeat up to 2 times)
    -q, --quiet                 suppress normal output
    -c, --config <file>         configuration file (default $GPSCTL_CONF, else /etc/gpsctl.conf)
    -p, --port <device>         specify the port device (default is '/dev/serial0')
    -j, --json                  select JSON query output (may repeat up to 3 times)
        --shared_port           allow use of a serial port that another process has open
    -a, --autobaud[=method]     infer baud rate using ascii, nmea, ubx data (default is ubx)
    -b, --baud <baud rate>      specify different host baud rate; any standard rate is allowed
    -M, --minbaud <baud rate>   specify minimum baud rate for autobaud (default is '9600', or "autobaud minimum" in gpsctl.conf); any standard rate is allowed
    -X, --maxbaud <baud rate>   specify maximum baud rate for autobaud (default is '921600', or "autobaud maximum" in gpsctl.conf); any standard rate is allowed
    -s, --sync[=method]         synchronize using ascii, nmea, ubx data (default is ubx)
    -B, --newbaud <baud rate>   change the U-Blox and host baud rates to the specified standard rate, from the rate given by -b or found by -a (with -a, that rate is also tried first); overrides "baud rate" in gpsctl.conf, which only --configure_for_timing applies
    -n, --nmea <yes/no>         configure whether the GPS sends NMEA data to the serial port (see "Yes or no values" below)
    -Q, --query <query type>    query the GPS for info (see "Query types" below)
        --satellites            configure the GPS Satellites only
        --configure_for_timing  configure the GPS for maximum timing precision
        --check_timing          check that the GPS matches the timing settings in gpsctl.conf and has a valid, accurate time; exits with an error if not
        --validate[=file]       check a configuration file (--validate=<file>, or the one gpsctl would read) without using the receiver; exits with an error if it has errors
        --save_config           save the GPS configuration to battery-backed RAM, and to flash, EEPROM and SPI flash if the module has them
        --reset                 reset the GPS
        --factory_reset=yes     restore the GPS to its factory defaults, erasing its saved configuration; the GPS goes back to 9600 baud
    -e, --echo[=seconds]        echo human-readable GPS data to stdout for the given time (0 or unspecified means forever)

    Arguments in <angle brackets> are required; they MUST be supplied.
    Arguments in [square brackets] are optional; they may be omitted.

    Additional information:

    Query types:
      fix         returns position, altitude, time and time pulse information
      version     returns hardware and software version of the GPS
      config      returns GPS configuration information
      satellites  returns currently visible satellite information from the GPS
      hardware    returns antenna, interference (jamming), noise and gain information from the GPS

    Yes or no values:
      yes         indicated by an initial character of 'y', 'Y', 't', 'T', or '1', or by 'on'
      no          indicated by anything else

    Examples:
      gpsctl --port=/dev/serial1 --baud 9600 --echo=5
        Selects the serial port "/dev/serial1", sets the host serial port baud rate to 9600, and
        echoes any received characters (presumably NMEA data) to stdout.
      gpsctl -p /dev/serial1 -b 9600 -e=5
        Exactly the same as the preceding example, using short options.

    Environment:
      GPSCTL_CONF=file  the configuration file, if -c is not given
      GPSCTL_TRACE=1  prints every byte sent to and received from the serial port, with times, to stderr
                      (for finding out what really happens on the port; unset or 0 turns it off)

If a number of seconds is given to `-e` it must be attached (`-e5`, `--echo=5`); with a space (`-e 5`) the echo
runs forever and `5` is treated as a stray argument.

### Autobaud
With `-a`, gpsctl works out the receiver's baud rate by trying the standard rates from the maximum down to the
minimum (921600 down to 9600 unless told otherwise).  Each rate costs about 1.5 seconds when the receiver is sending
NMEA, and more when it is not, so narrowing the range or saying where to look first saves time at every start-up:
* `baud rate = 115200` in the `[gpsctl]` section of `gpsctl.conf` says where the receiver belongs.  With `-a` that rate
  is tried first, with a single UBX poll, so a receiver that is already there is found at once, whether or not it is
  sending NMEA.  The usual boot-time `-a` finds a receiver at 115200 in well under a second.
  `--configure_for_timing` then moves the receiver to that rate (nothing is sent if it is already there); `gpsfeed` and
  the other programs only look.  `0`, or no line, means no preference: nothing is changed and `-a` starts from the top of
  the range.  `-B <rate>` on the command line overrides the file and, unlike the file, changes the
  receiver on every run, not only with `--configure_for_timing`.  It is applied before the other options, starting from
  wherever the receiver is now (the rate `-b` gives, or the one `-a` finds, so use `-a` unless you are sure), and nothing
  is sent if the receiver is already at that rate.  The change is not saved in the receiver by itself (add
  `--save_config`): after a reset or power loss it goes back to its saved rate.
  The shipped `ublox-init.service`, `etc/default/gpsctl` and `gpsfeed.service` no longer pass `-B 115200`, so an
  `/etc/gpsctl.conf` from an earlier version needs the `baud rate = 115200` line (or put `-B 115200` back in `PARAMS`,
  `CHECK_PARAMS` and `FEED_PARAMS`).  If it is not there, the rest of the range is tried as normal (the receiver is still
  changed to that rate afterwards); a miss costs one poll timeout, about 1.2 seconds, and sends the receiver only
  one short message at the wrong rate.
* `-M, --minbaud` and `-X, --maxbaud` set the lowest and highest rate tried.  The defaults can be set in the
  `[gpsctl]` section of `gpsctl.conf` as `autobaud minimum` and `autobaud maximum`; the command line overrides the file.
  A minimum above the maximum is an error.  A `baud rate` or `-B` rate outside the range is still tried first.

### Checking the timing setup
`gpsctl -a --check_timing` asks whether the receiver is set up for timing and has a good time, and prints
one line per check.  For example:

    PASS  Navigation engine: matches the configuration
    PASS  Time pulse settings: matches the configuration
    PASS  NMEA output: matches the configuration (RMC, ZDA on, the rest off)
    PASS  Satellites: matches the configuration (GPS, Galileo, GLONASS on, the rest off)
    PASS  Hardware: antenna OK (power on), jamming OK, noise 85, AGC 52.3%
    PASS  Fix: valid, 3D, 13 satellites used
    PASS  Time: valid and resolved
    PASS  Time accuracy: 8 ns (limit 1000 ns)
    PASS  Time pulse: UTC time base, UTC parameters available, next edge quantization error -8.415 ns
    Timing check: 9 passed, 0 failed, 0 skipped

* The first four compare the receiver with the settings in `gpsctl.conf`, the ones `--configure_for_timing` would
  apply: the navigation engine (dynamic model, fix mode, elevation, DoP and accuracy masks, C/No thresholds, the minimum satellite C/No if one
  is set, UTC standard), the time pulse (delays, periods and lengths, and its fixed settings: enabled, locked to GNSS, aligned to the
  top of the second, rising edge, UTC time grid), whether NMEA output is on and which sentences are selected, and which satellite
  systems are on, with the channel limits of those that are.  A difference is described
  (`dynamic model is Portable, the configuration says Stationary`); after three in one line, the rest are only counted.
  The fixed altitude is not compared (it only matters for 2D fixes).
* **Hardware** asks the receiver for UBX-MON-HW (also `-Q hardware`) and fails if the antenna supervisor reports a
  short or open circuit, or the interference monitor reports a warning or critical state.  A receiver without an
  antenna supervisor reports the antenna as unknown, and one with the interference monitor off reports "unknown or
  monitoring off"; neither is a failure.  The noise level and the gain (AGC) are shown but not judged.  `SKIP` if the
  receiver does not answer.
* The last four look at the receiver now: a valid fix, a valid and fully resolved time, a time accuracy of at most
  1000 ns (a receiver that has locked reports tens of nanoseconds), and the time pulse's time base being UTC with UTC
  parameters available (from `-Q fix`'s time pulse line; `SKIP` if the receiver does not answer).
* Any `FAIL` makes gpsctl exit with an error (`timing check failed: 1 of 9 checks failed`), so scripts can test it.
  A `SKIP` is not a failure.  The output is plain text; `-j` does not change it.
* Run it after `--configure_for_timing` (options run in a fixed order, so
  `gpsctl -a --configure_for_timing --check_timing` does both).  Right after a cold start the receiver may
  have no fix yet, so the live checks can fail until it has one.
* `ublox-init.service` runs it after configuring, with the options in `CHECK_PARAMS` (`/etc/default/gpsctl`), and the
  result is in the journal (`journalctl -u ublox-init`).  A failed check never stops chrony or gpsd from starting.
  Set `CHECK_PARAMS=` to switch it off.

### Looking at what happened at boot
`journalctl -u ublox-init -b` shows this boot's run of `ublox-init.service`: the version, whether the receiver was found
at once (`Synchronized on 115200 baud`) or after a search, the change of rate, and the timing check.
* A receiver that is already at the `baud rate` in `gpsctl.conf` is found with one poll.  A receiver at another rate (after
  `--factory_reset=yes` or a reset, or because you changed it) logs `No answer at 115200 baud; trying the other rates...`,
  listens at each rate in turn, and then moves the receiver to `baud rate`.  That has taken 14 to 24 seconds on the
  author's Pi 5.  Twice it took about a minute.  In the one of those where the receiver's NMEA was
  captured it carried `More than 100 frame errors, UART RX was disabled`: the receiver's serial input had been switched
  off, and it answers no poll until it comes back (it did, by itself, both times).  What caused the frame errors is
  not known.
* After `--factory_reset=yes` the receiver is at 9600 baud with its factory settings and nothing saved.  It can keep
  sending at the old rate for a few seconds before it changes; `gpsctl` asks again.  The next boot's `ublox-init`, or
  `gpsctl -a --configure_for_timing`, puts the receiver back as `gpsctl.conf` says.
* Straight after a reset the `Time pulse` check has been seen to `SKIP` (the receiver did not answer UBX-TIM-TP) for
  a minute or more, with the `Hardware` line saying `antenna initializing`.  A skip is not a failure.
* To see every byte, with times, add the line `GPSCTL_TRACE=1` to `/etc/default/gpsctl` and reboot (or stop `gpsfeed`
  and `gpsd` and run `systemctl restart ublox-init`).  A search at wrong rates logs thousands of lines, so save them with
  `journalctl -u ublox-init -b > ublox-init.txt`.  Remove the line afterwards.

## Examples
To autodetect the current baud rate, set the pi and u-blox module to 115200 baud, configure stationary mode, Galileo satellites, and NMEA ZDA output only, and to see what it's doing

     gpsctl -a --configure_for_timing -vv

To autodetect the current baud rate and configure satellites only

     gpsctl -a --satellites

To view the current u-blox config

     gpsctl -a -Q config

Verbosity: with `-v` and `-vv` gpsctl says what it is doing (which baud rates it tried, what it changed). Failures
always print the reason, even with `-q`.

## Configuration file
The file is the one named by `-c` (`--config`), else by the environment variable `GPSCTL_CONF`, else `/etc/gpsctl.conf`. A file named with `-c` must be readable; otherwise a missing file leaves gpsctl on its defaults (gpsfeed needs one).

A line that is neither `[section]` nor `name = value` stops both gpsctl and gpsfeed, which print the line and exit. That includes a comment after a section header (`[GPS] ; satellites`); a comment after a value is fine.

The `[gpsctl]` section determines which serial port gpsctl uses, the default verbosity, the default sync method and the range of baud rates that autobaud (`-a`) tries.
The other sections are used by `--satellites` and `--configure_for_timing`, and override the defaults
if present. Example configurations are in `etc/`: `gpsctl.conf` (the one below), `gpsctl.conf.loose` (Galileo,
and should almost always get a fix), `gpsctl.conf.ublox` (the u-blox 8 defaults) and `gpsctl.conf.default`
(the settings found after `--reset`).

Numbers must be written as numbers and nothing else: a value that isn't entirely a number, or is outside the range
its field allows, is reported on stderr and the default is used. Anything else on the line (units, remarks) goes in a
comment, which starts with ';' or '#' and runs to the end of the line, e.g.
`Antenna cable delay = 56 ; nanoseconds`. (A value can therefore not contain ';' or '#'.)

`gpsctl --validate` (or `--validate=<file>`, or `-c`, for another file) checks the file without touching the receiver, so it can be run
anywhere, before or after editing it.  It reports, with the line number:
* sections and entries that gpsctl does not read, which are otherwise ignored without a word (`[Galilei]` for `[Galileo]`,
  `Minimun elevation`), with the nearest real name.  A section whose name is nothing like a real one is matched by
  the entries in it, if more than half of them belong to one section;
* entries that are given twice (only the last one counts);
* values that are not what the entry takes (not a number, out of range, not yes/no, not a known name), using the same checks
  that a real run makes;
* settings that contradict each other or could never work (minimum channels above maximum, no satellite system enabled,
  a pulse longer than its period, `gpsfeed` taking its time from NMEA while NMEA or RMC is off, ...);
* entries that are missing, which is only a warning, as the default is used.  The `[gpsfeed]` section is not asked for, as
  gpsctl does not use it (some systems never run gpsfeed), but what is there is checked.  `gpsfeed --validate` asks for it instead.

It exits with 1 if there are errors (warnings alone give 0) and 0 otherwise.  A finding marked `fatal:` means the program would stop or refuse to run; `error:` means something is wrong but it carries on, and the line says what it does instead.  It cannot be combined with other options, except `-c`.  Its
report is word for word the C gpsctl's (`c-golden/compare_validate.py` checks that on the shipped files and a set of broken ones).

Yes/no values are decided by the first character (`y`, `t`, `1` or `on` for yes; `n`, `f`, `0` or `off` for no);
anything else is reported and the default is used. The NMEA version must be one of 2.1, 2.3, 4.0, 4.1, 4.10 or
4.11 (or 21, 23, 40, 41, 410, 411); anything else is reported and 4.1 is used. Dynamic model must be 0 or 2 to 10,
fix mode 1 to 3, minimum elevation -90 to 90, and UTC standard one of 0, 3, 5, 6, 7, 8 or 9.

Either BeiDou or GLONASS can be configured, but not both at the same time as GPS or Galileo. If neither GPS nor
Galileo is enabled, you can enable both BeiDou and GLONASS. If you try with GPS or Galileo enabled, the `[gpsctl]`
option "prefer beidou to glonass if both enabled" (default: no) decides which one is used.

An example which configures for Galileo satellites:

    #
    # example gpsctl.conf which enables Galileo
    #   C/No threshold reduced to 20 from the original gpsctl's 40
    #   This gets a fix on 14 satellites in my home testing with an indoor GPS antenna 
    #
    [gpsctl]
    port = /dev/ttyAMA0
    # sync method: ASCII = 1, NMEA = 2, UBX = 3
    sync method = ubx
    verbosity = 0
    # the rate the receiver belongs at: --configure_for_timing moves it there, -a tries it first (0 or no line: leave it alone)
    baud rate = 115200
    # the range of baud rates that -a (autobaud) tries; -M and -X on the command line override these
    autobaud minimum = 9600
    autobaud maximum = 921600
    # Only one of Beidou and GLONASS can be used at the same time
    # so rather than error out trying to enable both
    # choose which one to use
    prefer beidou to glonass if both enabled = no

    [NMEA]
    # enabled = true / false
    enabled = true
    # version = 2.1 / 2.3 / 4.0 / 4.1 / 4.11
    version = 4.1
    GGA = off
    GLL = off
    GSA = off
    GSV = off
    RMC = on
    VTG = off
    GRS = off
    GST = off
    ZDA = on

    [GPS]
    enabled = yes
    minimum channels=8
    maximum channels=16

    [SBAS]
    enabled = no
    minimum channels=1
    maximum channels=3

    [Galileo]
    enabled = yes
    minimum channels=4
    maximum channels=8

    [Beidou]
    enabled = no
    minimum channels=8
    maximum channels=16

    [IMES]
    enabled = no
    minimum channels=0
    maximum channels=8

    [QZSS]
    enabled = no
    minimum channels=0
    maximum channels=3

    [GLONASS]
    enabled = yes
    minimum channels=8
    maximum channels=14

    [Navigation Engine]
    # Dynamic model: Portable = 0, Stationary = 2, Pedestrian = 3, Automotive = 4, Sea = 5, Air1G = 6, Air2G = 7, Air4G = 8, Watch = 9, Bike = 10
    Dynamic model =                Stationary
    # Fix mode: 2D only = 1, 3D only = 2, auto 2D/3D = 3
    Fix mode =                     3D only
    Fixed altitude (2D) =          0.00 ; meters
    Fixed altitude variance (2D) = 0.0000 ; meters^2
    Minimum elevation =            20 ; degrees
    Position DoP mask =            10.0
    Time DoP mask =                10.0
    Position accuracy mask =       40 ; meters
    Time accuracy mask =           40 ; meters
    Static hold threshold =        0 ; cm/s
    Dynamic GNSS timeout =         60 ; seconds
    Threshold above C/No =         8 ; satellites
    C/No threshold =               20 ; dBHz
    # Minimum satellite C/No: a satellite weaker than this is not used (UBX-CFG-NAVX5 minCNO).  This is not the same as
    # "C/No threshold" above, which works on the whole solution.  0 leaves the receiver's own value alone (about 6 dBHz).
    # 25 drops weak, low satellites that add little; lower it (20, or 0) if the antenna has a poor view of the sky.
    Minimum satellite C/No =       25 ; dBHz
    Static hold max distance =     0 ; meters
    # UTC Standard: Auto = 0, USNO = 3, EU = 5, GLONASS = 6, BeiDou = 7, NPLI = 8, NICT = 9
    UTC standard =                 USNO

    [Time Pulse]
    # the nanoseconds / microseconds after the numbers are just reminders, they don't mean anything to the config parser
    Antenna cable delay = 56 ; nanoseconds
    RF group delay = 20 ; ns
    Unlocked pulse period = 1000000 ; microseconds
    Unlocked pulse length = 0
    Locked pulse period = 1000000 ; microseconds
    Locked pulse length = 500000 ; microseconds
    User configurable delay = 0

## Status and testing
See [docs/STATUS.md](docs/STATUS.md): 141 unit tests (109 for gpsctl, 32 for gpsfeed); a comparison against the real C program in 237 command-line
scenarios (identical output and identical frames sent to a fake receiver); the main options run on a real u-blox M8
(protocol 18) on a Raspberry Pi UART. Not yet run on real hardware: the cross-compile step of `build.sh`, the
listen-first autobaud pass, UTC standards 5/8/9. The [Changelog](Changelog) includes the C program's history.

## Layout

| path | what |
|---|---|
| `src/` | the library: UBX/NMEA messages, serial layer, synchronizers, commands, config, CLI (`cli.rs`, `queries.rs`) |
| `src/bin/gpsctl.rs` | the `gpsctl` program |
| `examples/nmea_tool.rs` | older diagnostic tool (`cargo run --example nmea_tool -- --help`) |
| `etc/` | example configuration files: gpsctl, chrony, and the systemd units and drop-ins |
| `c-golden/` | golden data produced by the real C code, and the C-versus-Rust comparison scripts |
| `tools/fake_m8.py` | a fake receiver on a pty, for trying the tool without hardware |
| `docs/STATUS.md` | status, verification and findings |

## How is gpsctl licensed?
*gpsctl* is licensed with the permissive MIT license. The original program is by Tom Dilatush:
> Created: October 18, 2017
> Author: Tom Dilatush <tom@dilatush.com>  
> Github:  
> License: MIT
>
> Copyright 2017 Tom Dilatush
>
> Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated
> documentation files (the "Software"), to deal in the Software without restriction, including without limitation
> the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and
> to permit persons to whom the Software is furnished to do so.
>
> The above copyright notice and this permission notice shall be included in all copies or substantial portions of
> the Software.
>
> THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO
> THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE A
> AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
> TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
> SOFTWARE.

This port is also released under the MIT licence (see `LICENSE`).

## Version numbers
From release 2.1.0, gpsctl-rs uses [semantic versioning](https://semver.org/), `MAJOR.MINOR.PATCH`: the major number
changes when options, configuration settings, output or exit status change in a way that could break existing use, the
minor number when something is added in a compatible way (a new option or setting, say), and the patch number for bug
fixes only.  Earlier releases (up to 2.00) used two-part numbers; 2.00 corresponds to 2.0.0.  It uses the same number as the C release
it matches ([gpsctl](https://github.com/philrandal/gpsctl)).

`gpsctl -V` (or `--version`) also says when and for what the program was built, which helps when reporting a problem:

    gpsctl version 3.1.7
    built 2026-12-15 08:34:37 UTC
    architecture aarch64, 64-bit, little-endian
    compiler rustc 1.100.1

The build time is in UTC (set `SOURCE_DATE_EPOCH` for a reproducible build) and the architecture is the one the binary was
built for, so a cross-compiled build says `aarch64`.  `build.rs` records the date and the compiler version; it uses only
the standard library.

## History
The original *gpsctl* was written by Tom Dilatush. Phil Randal forked it, adding the configuration file,
Galileo and timing support, and much more; this Rust port follows his C version.

## In Memoriam

Tom Dilatush (aka slightlyloony on here, slightlyloony1 on Twitter), sadly passed away on February 14th, 2024, from Amyotrophic lateral sclerosis (ALS), also known as motor neurone disease (MND).

If you find this program useful, please consider donating to your local ALS / MND charity.
