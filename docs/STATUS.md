# gpsctl Rust port: status and maintenance guide (consolidated 2026-12-02)

Rust port of gpsctl (std-only, no dependencies), philrandal/gpsctl-rs, local /home/claude/gpsctl-rs, base branch `main`. This file is also the repo's docs/STATUS.md. The working rules, build/test commands, behaviours and hardware facts shared by both programs are in claude/gpsctl-c-status.md; the timing check is in claude/gpsctl-timing-check.md. Keep the three in step.

## Current state
- **Release 2.4.1** (no code change: the C release's etc/ files and README changes, byte for byte, and its hardening, which has no Rust counterpart; the version number moves to 2.4.1 to match C). Before it, **release 2.4.0** (adds `-Q hardware` and the "Hardware" check, MON-HW, and the "Minimum satellite C/No" setting, CFG-NAVX5 minCNO, default 0 = off; before it 2.3.1 = main dec5c4e, names in the example configs, and 2.3.0 = main 966802e). The owner tags releases. The Rust port has the same version number as the C release it matches. 104 tests; `compare_cli.py` 221 of 221 identical to the C program at default, -v and -vv. MON-HW was run on the real M8 (boot check 8 of 8 on ntp2); the minimum C/No setting was run against the fake receiver only. Everything through 2.3.0 was run on the real M8.
- Ported from C and equal to it: all options, parser and constraints, action order, verbosity messages, exit status, JSON (cJSON number printing), port-hangup recovery, listen-first autobaud with the `-B` probe, GNSS change with Galileo restart, factory reset, quiet-line wait, TIM-TP in `-Q fix`, MON-HW (`-Q hardware` and the Hardware check), `--check_timing`, the non-M8 warning, strict config readers, names in gpsctl.conf, minimum/maximum channel check, whole-word sync method, `-V` build lines, overflow warning.
- Deliberately not ported: C `--test` (removed from C too). `--reset` is never retried after a hangup (C retries it). Rust extras: `GPSCTL_CONF` (config file path) and `GPSCTL_TRACE=1` (byte trace; the C program also has `GPSCTL_TRACE`).

## Where things are (src/)
- `cli.rs` option table, parsing, constraints, actions, `version_text()`, `parse_msg_caused()` (builds C's error chain), `sync_method_from()`; `queries.rs` (-Q), `commands.rs` (poll-and-send sequences, `with_recovery`), `config.rs` (ini reader, strict getters, `Config::choice()`, `strtol0()` returns (value, overflowed)), `cfg_gnss.rs` (CFG-GNSS, channel range check in `Settings::from_config`), `cfg_nav5_cfg.rs` (CFG-NAV5; name tables, `dynamic_model`, `fix_mode`, `utc_standard`), `cfg_tp5.rs`, `cfg_msg.rs`, `cfg_nmea.rs`, `cfg_prt.rs` (baud), `cfg_cfg.rs` (save/reset masks), `cfg_rate.rs`, `mon_ver.rs`, `mon_hw.rs`, `nav_pvt.rs`, `nav_sat.rs`, `timing_check.rs`, `serial.rs` (`Transport`, std-only `SttyPort` using stty and libc calls std links), `ubx_io.rs`, `sync.rs`, `sim.rs` (virtual-clock receiver for tests), `build.rs` (std-only; sets GPSCTL_BUILD_DATE honouring SOURCE_DATE_EPOCH, and GPSCTL_RUSTC; reruns on SOURCE_DATE_EPOCH, src, Cargo.toml, itself). `src/bin/gpsctl.rs` is the program, `examples/nmea_tool.rs` an older diagnostic tool.
- `c-golden/`: harnesses compiled against the real C ublox.c (`gen*.c`, `cmd_harness.c`, `sync_harness.c`, `misc_harness.c`, `gnss_harness.c`), fake receivers (`fake_any.py` with FAKE_BAUD/FAKE_STATEFUL, `fake_baud.py`, `fake_flood.py`, `fake_gnss.py`, `fake_stream.py`), golden files included by the tests, `compare_cli.py`, `compare_hangup.py`. The generators need a checkout of the C repo.

## Rust-specific rules and gotchas
- Port every C change with identical warning/error text; add compare_cli scenarios and unit tests; run the three verbosity levels.
- `cargo test` does not rebuild the release binary: `cargo build --release` before comparing.
- Release files: `VERSION` in cli.rs, Cargo.toml, Cargo.lock, README, Changelog, docs/STATUS.md.
- A comparison scenario for a `-B` miss was dropped: the fake does not follow the baud change, so the frames vary between runs. It is covered by unit tests and a manual run.
- Pty hygiene in tests: open masters with O_CLOEXEC or stty children keep them open and hangup tests go flaky. Linux discards what is queued in a pty when the far end closes.
- A comparison at the shipped config's verbosity (0) hides verbose-only differences: always add -v and -vv runs.

## `ublox` crate notes (0.10.0; used only to cross-check frames, not a dependency)
No typed CFG-NMEA; `cfg_val` only on protocol 27+; Watch model (9) needs feature `ubx_proto27`; `CfgNav5Params::all()` is 0xFFFF but gpsctl sends 0x05F7; the builder clamps where C wraps; needs rustc >= 1.88; no serial layer.

## Verified against the C program and the receiver
- Frames identical to C for CFG-NAV5/NMEA/GNSS/MSG/PRT/RATE/TP5, MON-VER, NAV-PVT (incl. `correct_time()`, which copies C's leap-second flaw), NAV-SAT (golden cases from the real C functions); `change_baud()` frames and host-baud sequence identical on 5 cases; command layer 53 golden cases; hangup recovery compared by `compare_hangup.py` (one OS-level message differs: C "could not retrieve terminal attributes", Rust "serial port hung up (device disconnected?)").
- Real M8: every option of the Rust command line has been run (2026-11-21 onward), then the later features with the C build and finally 2.3.0 on both.
- Hardware lessons: a host at twice the receiver's rate sees NMEA as garbage (`$` arrives as 0x60); a poll reply queues behind the once-a-second NMEA burst (about 1.2 KB; at 9600 baud a burst takes over a second, hence the line-rate-scaled waits); an unsaved CFG-PRT change reverts on reset (autobaud finds it); the first CFG-PRT read was occasionally garbled for about 36 ms after opening (reads are retried up to 3 times, sets never); the receiver ignores the fixed-altitude variance under mask 0x05F7 (2D only), so a 1 -> 0 write difference is harmless.

## Not verified / accepted
USB hangup recovery on a real adapter; 9600-baud reply lateness not measured on the M8; cause of the start-up garble unknown; no JSON schema or serde (JSON is hand-printed to match cJSON).

## Rust code lessons
Round, don't truncate; echo unknown body bytes; validate body sizes before indexing; skip no-op writes; one fd for write and read; consume trailing ACKs; refuse a port another process holds; size waits by line rate; strict config numbers with units in comments; check for hangup on zero-length reads; do not repeat a cold-start reset automatically; compare against the real program at every verbosity.
