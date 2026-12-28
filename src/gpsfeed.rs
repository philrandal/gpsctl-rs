//! gpsfeed: reads the receiver's time messages and feeds chrony's SOCK refclock directly, so gpsd is not
//! needed.  Port of gpsfeed.c; the sample, the gating and the log text are the same.
//!
//! chrony reads the PPS edge itself; this only labels the second (use it with `noselect`).  The time comes from NMEA
//! ZDA (RMC if no ZDA arrives for 3 s) or, with `[gpsfeed] source = ubx`, from UBX-NAV-PVT.  The leap indicator comes
//! from UBX-NAV-TIMELS, polled every 30 s.  The pure parts live here so they can be tested; `src/bin/gpsfeed.rs` has
//! the port loop.

use std::io;

/// chrony's refclock_sock.c magic ("SOCK").
pub const SOCK_MAGIC: i32 = 0x534f_434b;

/// One sample for chrony's SOCK refclock: arrival time, reference minus arrival, leap indicator.
#[derive(Debug, Clone, PartialEq)]
pub struct Sample {
    pub tv_sec: i64,
    pub tv_usec: i64,
    pub offset: f64,
    pub leap: i32,
}

impl Sample {
    /// chrony's `struct sock_sample`: struct timeval, double offset, int pulse, int leap, int pad, int magic, in the
    /// machine's own byte order and with the platform's timeval width (40 bytes on 64-bit).
    pub fn encode(&self) -> Vec<u8> {
        let mut v = Vec::with_capacity(40);
        if cfg!(target_pointer_width = "64") {
            v.extend_from_slice(&self.tv_sec.to_ne_bytes());
            v.extend_from_slice(&self.tv_usec.to_ne_bytes());
        } else {
            v.extend_from_slice(&(self.tv_sec as i32).to_ne_bytes());
            v.extend_from_slice(&(self.tv_usec as i32).to_ne_bytes());
        }
        v.extend_from_slice(&self.offset.to_ne_bytes());
        v.extend_from_slice(&0i32.to_ne_bytes()); // pulse
        v.extend_from_slice(&self.leap.to_ne_bytes());
        v.extend_from_slice(&0i32.to_ne_bytes()); // pad
        v.extend_from_slice(&SOCK_MAGIC.to_ne_bytes());
        v
    }
}

/// timegm(): seconds since 1970 for a UTC date and time (seconds may be 60, which carries into the next minute).
pub fn timegm(year: i32, mon: i32, day: i32, hh: i32, mm: i32, ss: i32) -> i64 {
    // days from civil (Howard Hinnant's algorithm)
    let y = if mon <= 2 { year - 1 } else { year } as i64;
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let m = mon as i64;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + day as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146097 + doe - 719468;
    days * 86400 + hh as i64 * 3600 + mm as i64 * 60 + ss as i64
}

/// NMEA checksum: `$...*HH` with exactly two hex digits after the star.
pub fn nmea_checksum_ok(line: &str) -> bool {
    let b = line.as_bytes();
    let star = match line.rfind('*') {
        Some(i) => i,
        None => return false,
    };
    if b.first() != Some(&b'$') || b.len() - star < 3 {
        return false;
    }
    let hex: Vec<u8> = b[star + 1..].iter().copied().take_while(|c| c.is_ascii_hexdigit()).collect();
    if hex.len() != 2 {
        return false;
    }
    let want = u8::from_str_radix(std::str::from_utf8(&hex).unwrap(), 16).unwrap();
    b[1..star].iter().fold(0u8, |a, &c| a ^ c) == want
}

/// UBX frame parser (one frame at a time, started by 0xB5).
#[derive(Debug, Clone, Copy, PartialEq)]
enum UState {
    Idle,
    Sync2,
    Header,
    Payload,
    CkA,
    CkB,
}

#[derive(Debug)]
pub struct UbxParser {
    state: UState,
    pub cls: u8,
    pub id: u8,
    pub len: usize,
    got: usize,
    pub payload: [u8; 128],
    ck_a: u8,
    ck_b: u8,
}

impl UbxParser {
    pub fn new() -> UbxParser {
        UbxParser { state: UState::Idle, cls: 0, id: 0, len: 0, got: 0, payload: [0; 128], ck_a: 0, ck_b: 0 }
    }
    pub fn active(&self) -> bool {
        self.state != UState::Idle
    }
    pub fn start(&mut self) {
        self.state = UState::Sync2;
    }
    pub fn reset(&mut self) {
        self.state = UState::Idle;
    }
    /// One byte of a frame that began with 0xB5.  True when a complete frame with a correct checksum is held in
    /// `cls`, `id`, `payload` and `len`.
    pub fn feed(&mut self, c: u8) -> bool {
        match self.state {
            UState::Sync2 => {
                if c == 0x62 {
                    self.state = UState::Header;
                    self.got = 0;
                    self.ck_a = 0;
                    self.ck_b = 0;
                } else {
                    self.state = UState::Idle;
                }
                false
            }
            UState::Header => {
                self.ck_a = self.ck_a.wrapping_add(c);
                self.ck_b = self.ck_b.wrapping_add(self.ck_a);
                match self.got {
                    0 => self.cls = c,
                    1 => self.id = c,
                    2 => self.len = c as usize,
                    _ => self.len |= (c as usize) << 8,
                }
                self.got += 1;
                if self.got == 4 {
                    if self.len > self.payload.len() {
                        self.state = UState::Idle; // not one we want
                        return false;
                    }
                    self.got = 0;
                    self.state = if self.len > 0 { UState::Payload } else { UState::CkA };
                }
                false
            }
            UState::Payload => {
                self.payload[self.got] = c;
                self.got += 1;
                self.ck_a = self.ck_a.wrapping_add(c);
                self.ck_b = self.ck_b.wrapping_add(self.ck_a);
                if self.got == self.len {
                    self.state = UState::CkA;
                }
                false
            }
            UState::CkA => {
                self.state = if c == self.ck_a { UState::CkB } else { UState::Idle };
                false
            }
            UState::CkB => {
                self.state = UState::Idle;
                c == self.ck_b
            }
            UState::Idle => false,
        }
    }
}

pub fn frame(cls: u8, id: u8, body: &[u8]) -> Vec<u8> {
    let mut f = vec![0xB5, 0x62, cls, id, (body.len() & 0xFF) as u8, (body.len() >> 8) as u8];
    f.extend_from_slice(body);
    let (a, b) = crate::fletcher(&f[2..]);
    f.push(a);
    f.push(b);
    f
}

/// UBX-NAV-TIMELS poll (class 01, id 26, no body).
pub fn timels_poll() -> Vec<u8> {
    frame(0x01, 0x26, &[])
}

/// CFG-MSG, 3-byte form: NAV-PVT once a second on the current port.
pub fn pvt_enable() -> Vec<u8> {
    pvt_rate(1)
}

/// CFG-MSG, 3-byte form: NAV-PVT at `rate` (0 off) on the current port.
pub fn pvt_rate(rate: u8) -> Vec<u8> {
    frame(0x06, 0x01, &[0x01, 0x07, rate])
}

/// CFG-MSG poll, 2-byte form: NAV-PVT's rate on every port.
pub fn pvt_rate_poll() -> Vec<u8> {
    frame(0x06, 0x01, &[0x01, 0x07])
}

/// On a clean exit: the frame that puts NAV-PVT back as it was found, or None if there is nothing to do (it was not enabled
/// by us, its original rate is not known, or it is what we set anyway).  A later `gpsctl --save_config` would otherwise save
/// our change.
pub fn pvt_restore(f: &Feed) -> Option<(Vec<u8>, String)> {
    if !f.use_ubx || !f.pvt_enabled || f.pvt_state != 2 {
        return None;
    }
    match f.pvt_orig {
        Some(0) => Some((pvt_rate(0), "gpsfeed: UBX-NAV-PVT switched off again".to_string())),
        Some(r) if r != 1 => Some((pvt_rate(r), format!("gpsfeed: UBX-NAV-PVT set back to its rate of {r}"))),
        _ => None,
    }
}

/// 0, 1 (insert) or 2 (delete) from a 24-byte NAV-TIMELS body; None if the length is wrong.  A leap second more than
/// 24 hours away, already past, or with unknown timing gives 0.
pub fn leap_from_timels(pl: &[u8]) -> Option<i32> {
    if pl.len() != 24 {
        return None;
    }
    let valid = pl[23];
    let ls_change = pl[11] as i8;
    let tto = i32::from_le_bytes([pl[12], pl[13], pl[14], pl[15]]);
    if valid & 0x02 == 0 {
        return Some(0);
    }
    if ls_change == 0 || tto <= 0 || tto > 86400 {
        return Some(0);
    }
    Some(if ls_change > 0 { 1 } else { 2 })
}

/// What the command line asked for.
#[derive(Debug, PartialEq)]
pub enum Parsed {
    Run(Args),
    Help,
    Version,
    /// a message for stderr (exit status 2); "try gpsfeed --help" is added by the caller
    Usage(String),
}

#[derive(Debug, PartialEq, Default)]
pub struct Args {
    pub baud: Option<u32>,
    pub conf: Option<String>,
    pub socket: Option<String>,
    pub query: Option<String>,
    pub verbose: u32,
    pub autobaud: bool,
    pub validate: bool,
    pub validate_file: Option<String>, // --validate=FILE
}

pub const HELP: &str = "gpsfeed - feed chrony's SOCK refclock from a u-blox receiver, in place of gpsd

usage: gpsfeed [options]

  -a, --autobaud       find the receiver's rate: listen at -B (or \"baud rate\") first, then at the other rates between
                       [gpsctl] autobaud minimum and maximum, at the start and whenever the data turns
                       garbled (it listens; with source = ubx, one poll is sent
                       at the first rate at the start)
  -B, --baud=RATE      serial rate of the receiver (default: \"baud rate\" in
                       gpsctl.conf, else 115200); with -a, the first rate tried
  -c, --config=FILE    configuration file (default $GPSCTL_CONF, else /etc/gpsctl.conf)
      --validate[=FILE]  check the configuration file (FILE, or see -c) as gpsfeed reads it, without touching the receiver: unknown, misspelt
                       or repeated entries, missing entries, bad values; exits with 1 if there are errors.  Not to be used with other options
  -q, --query-port=PATH  make a pseudo-terminal, with a symlink at PATH, that gpsctl can use as its port to query the
                       receiver while gpsfeed runs: gpsctl -p PATH -Q fix.  Only UBX polls (read-only requests) get
                       through; anything else is refused.  Or [gpsfeed] query port in the configuration.  Its group is the
                       receiver port's, or [gpsfeed] query group; mode 0660
  -s, --socket=PATH    chrony's SOCK refclock socket (default: [gpsfeed] socket in the
                       configuration, else /var/run/chrony.clk.ttyAMA0.sock)
  -v, --verbose        show each sample; given twice, also the leap data and bad checksums
  -V, --version        print the version and exit
  -h, --help           print this help and exit

The configuration file is gpsctl's: [gpsctl] port, and [gpsfeed] socket, source (nmea or ubx),
leap (yes or no), query port and query group.  Run it as root; chrony's socket is root-only.  Use it instead of gpsd,
not with it: they would both want the port.
";

/// getopt_long() in miniature: `-B 115200`, `-B115200`, `--baud 115200`, `--baud=115200`, clustered `-vv`, unique prefixes
/// of the long names, and `--` to end the options.  Like getopt, the first `-h`, `-V` or bad option ends the parse.
pub fn parse_args(args: &[String]) -> Parsed {
    const LONG: [(&str, char, bool); 9] =
        [("autobaud", 'a', false), ("baud", 'B', true), ("config", 'c', true), ("query-port", 'q', true), ("socket", 's', true), ("verbose", 'v', false), ("version", 'V', false), ("help", 'h', false), ("validate", '\0', false)];
    let mut out = Args::default();
    let mut it = args.iter();
    // apply one option; None = carry on, Some = stop with this result
    fn apply(out: &mut Args, opt: char, value: Option<String>) -> Option<Parsed> {
        match opt {
            // the whole argument must be a number, and one of the standard rates (as gpsctl's -B requires)
            'B' => match value.as_deref().and_then(|v| v.parse::<u32>().ok()).filter(|b| crate::serial::VALID_BAUDS.contains(b)) {
                Some(b) => out.baud = Some(b),
                None => return Some(Parsed::Usage(format!(
                    "gpsfeed: the specified baud rate (\"{}\") is not a valid one (4800, 9600, 19200, etc.)", value.unwrap_or_default()))),
            },
            'c' => out.conf = value,
            'q' => out.query = value,
            's' => out.socket = value,
            'a' => out.autobaud = true,
            '\0' => {
                out.validate = true;
                if let Some(file) = value.filter(|f| !f.is_empty()) {
                    out.validate_file = Some(file);
                }
            }
            'v' => out.verbose += 1,
            'V' => return Some(Parsed::Version),
            _ => return Some(Parsed::Help),
        }
        None
    }
    while let Some(a) = it.next() {
        if a == "--" {
            if let Some(extra) = it.next() {
                return Parsed::Usage(format!("gpsfeed: unexpected argument \"{extra}\""));
            }
            break;
        }
        if let Some(long) = a.strip_prefix("--") {
            let (name, inline) = match long.split_once('=') {
                Some((n, v)) => (n, Some(v.to_string())),
                None => (long, None),
            };
            let hits: Vec<_> = LONG.iter().filter(|(n, _, _)| n.starts_with(name) && !name.is_empty()).collect();
            let hit = hits.iter().find(|(n, _, _)| *n == name).or(if hits.len() == 1 { hits.first() } else { None });
            let Some(&&(lname, opt, takes)) = hit else {
                return Parsed::Usage(if hits.len() > 1 { format!("gpsfeed: option '{a}' is ambiguous") } else { format!("gpsfeed: unrecognized option '{a}'") });
            };
            let value = if takes {
                match inline.or_else(|| it.next().cloned()) {
                    Some(v) => Some(v),
                    None => return Parsed::Usage(format!("gpsfeed: option '--{lname}' requires an argument")),
                }
            } else if opt == '\0' {
                inline // --validate takes an argument only when it is attached
            } else if inline.is_some() {
                return Parsed::Usage(format!("gpsfeed: option '--{lname}' doesn't allow an argument"));
            } else {
                None
            };
            if let Some(p) = apply(&mut out, opt, value) {
                return p;
            }
        } else if a.len() > 1 && a.starts_with('-') {
            let chars: Vec<char> = a[1..].chars().collect();
            let mut i = 0;
            while i < chars.len() {
                let opt = chars[i];
                match LONG.iter().find(|(_, o, _)| *o == opt) {
                    None => return Parsed::Usage(format!("gpsfeed: invalid option -- '{opt}'")),
                    Some(&(_, _, true)) => {
                        let rest: String = chars[i + 1..].iter().collect();
                        let value = if !rest.is_empty() { Some(rest) } else { it.next().cloned() };
                        match value {
                            Some(v) => {
                                if let Some(p) = apply(&mut out, opt, Some(v)) {
                                    return p;
                                }
                            }
                            None => return Parsed::Usage(format!("gpsfeed: option requires an argument -- '{opt}'")),
                        }
                        break;
                    }
                    Some(&(_, _, false)) => {
                        if let Some(p) = apply(&mut out, opt, None) {
                            return p;
                        }
                    }
                }
                i += 1;
            }
        } else {
            return Parsed::Usage(format!("gpsfeed: unexpected argument \"{a}\""));
        }
    }
    Parsed::Run(out)
}

/// Finding the receiver's rate (-a): listen only, nothing is sent.  gpsctl learned the hard way that every request sent at a
/// wrong rate makes frame errors, and after about 100 of them the receiver switches its UART receiver off for minutes.  A
/// rate is accepted when a checksum-valid NMEA sentence or UBX frame comes through at it.
pub struct Detector {
    line: Vec<u8>,
    overflow: bool,
    ubx: UbxParser,
}

impl Detector {
    pub fn new() -> Detector {
        Detector { line: Vec::new(), overflow: false, ubx: UbxParser::new() }
    }

    /// True when a checksum-valid NMEA sentence or UBX frame has just ended.
    pub fn byte(&mut self, c: u8) -> bool {
        if self.ubx.active() {
            return self.ubx.feed(c);
        }
        if c == 0xB5 {
            self.ubx.start();
            self.line.clear();
            return false;
        }
        if c == b'$' {
            self.line.clear();
            self.overflow = false;
        }
        if c == b'\r' || c == b'\n' {
            let ok = !self.line.is_empty() && !self.overflow && nmea_checksum_ok(&String::from_utf8_lossy(&self.line));
            self.line.clear();
            return ok;
        }
        if self.line.len() < 255 {
            self.line.push(c);
        } else {
            self.overflow = true;
        }
        false
    }
}

/// The rates -a tries: `first` (if above 0), then the standard rates from the highest down to the lowest, within
/// min..=max.
pub fn rates_to_try(first: u32, min: u32, max: u32) -> Vec<u32> {
    const RATES: [u32; 9] = [921_600, 460_800, 230_400, 115_200, 57_600, 38_400, 19_200, 9_600, 4_800];
    let mut v = Vec::new();
    if first > 0 {
        v.push(first);
    }
    v.extend(RATES.iter().copied().filter(|&b| b != first && b >= min && b <= max));
    v
}

/// Parsed arrival time, in seconds and microseconds since 1970.
#[derive(Debug, Clone, Copy)]
pub struct Arrival {
    pub sec: i64,
    pub usec: i64,
}

impl Arrival {
    fn as_f64(&self) -> f64 {
        self.sec as f64 + self.usec as f64 / 1e6
    }
}

pub struct Feed {
    pub verbose: u32,
    pub leap_enabled: bool,
    pub use_ubx: bool,
    sink: Box<dyn FnMut(&Sample) -> io::Result<()>>,
    sock_path: String,
    line: Vec<u8>,
    overflow: bool,
    last_good: f64, // monotonic seconds of the last RMC with status A
    last_zda: f64,  // monotonic seconds of the last ZDA used (or of opening the port)
    rmc_noted: bool, // "taking the time from RMC" has been said (once per run, not per port open)
    send_failing: bool,
    last_sample: f64,    // monotonic seconds of the last sample sent (or of opening the port)
    silent_warned: bool, // "no sample for 10 s" has been said
    last_valid: f64,     // monotonic seconds of the last checksum-valid NMEA sentence or UBX frame
    last_byte: f64,      // monotonic seconds of the last byte received
    opened_at: f64,      // monotonic seconds when the port was (re)opened or the rate last changed
    garbled_warned: bool,
    /// -a was given: the caller searches for the receiver's rate itself, so the garbled warning is left to it
    pub autobaud: bool,
    /// the baud rate in use (for messages)
    pub baud: u32,
    pub sent: u64,
    leap: i32,
    leap_until: f64,
    ubx: UbxParser,
    /// NAV-PVT (source = ubx) is left as it was found: before enabling it the caller polls its rate (`pvt_rate_poll`) and
    /// sets `pvt_state` to 1; the answer sets `pvt_orig` and `pvt_state` to 2.  0 = not asked yet, 1 = waiting, 2 = known
    /// (or given up on, with `pvt_orig` None).
    pub pvt_state: u8,
    pub pvt_asked_at: f64,
    /// index of our port in the CFG-MSG answer: 1 for UART1 (the default), 3 for USB
    pub pvt_port: usize,
    /// the rate the answer gave for our port (0 = off), None if not known
    pub pvt_orig: Option<u8>,
    /// the enable has been sent
    pub pvt_enabled: bool,
    /// log lines waiting to be printed (the caller drains them)
    pub messages: Vec<String>,
}

impl Feed {
    pub fn new(sock_path: &str, sink: Box<dyn FnMut(&Sample) -> io::Result<()>>) -> Feed {
        Feed {
            verbose: 0,
            leap_enabled: true,
            use_ubx: false,
            sink,
            sock_path: sock_path.to_string(),
            line: Vec::new(),
            overflow: false,
            last_good: -1e9,
            last_zda: 0.0,
            rmc_noted: false,
            send_failing: false,
            last_sample: 0.0,
            silent_warned: false,
            last_valid: -1e9,
            last_byte: -1e9,
            opened_at: 0.0,
            garbled_warned: false,
            autobaud: false,
            baud: 0,
            sent: 0,
            leap: 0,
            leap_until: 0.0,
            ubx: UbxParser::new(),
            pvt_state: 0,
            pvt_asked_at: 0.0,
            pvt_port: 1,
            pvt_orig: None,
            pvt_enabled: false,
            messages: Vec::new(),
        }
    }

    /// After (re)opening the port.
    pub fn reset(&mut self, now: f64) {
        self.line.clear();
        self.overflow = false;
        self.last_good = -1e9;
        self.last_zda = now;
        self.last_sample = now;
        self.silent_warned = false;
        self.last_valid = -1e9;
        self.last_byte = -1e9;
        self.opened_at = now;
        self.garbled_warned = false;
        self.ubx.reset();
    }

    fn say(&mut self, text: String) {
        self.messages.push(text);
    }

    #[allow(clippy::too_many_arguments)]
    fn emit(&mut self, year: i32, mon: i32, day: i32, hh: i32, mm: i32, ss: i32, frac: f64, fix_ok: bool, arrival: Arrival, from: &str, now: f64) {
        if year < 2020 || !(1..=12).contains(&mon) || !(1..=31).contains(&day) || !(0..=23).contains(&hh) || !(0..=59).contains(&mm) || !(0..=60).contains(&ss) {
            return;
        }
        let gps = timegm(year, mon, day, hh, mm, ss) as f64 + frac;
        let offset = gps - arrival.as_f64();
        if !fix_ok || !(-0.9..=0.9).contains(&offset) {
            if self.verbose > 0 {
                self.say(format!("skipped {from}: {}", if fix_ok { "offset out of range" } else { "no valid fix" }));
            }
            return;
        }
        let leap = if self.leap_enabled && now < self.leap_until { self.leap } else { 0 };
        let sample = Sample { tv_sec: arrival.sec, tv_usec: arrival.usec, offset, leap };
        if let Err(e) = (self.sink)(&sample) {
            if !self.send_failing {
                let why = e.to_string();
                let why = why.split(" (os error").next().unwrap_or(&why).to_string();
                self.say(format!("gpsfeed: cannot send to {}: {} (will keep trying)", self.sock_path, why));
            }
            self.send_failing = true;
            return;
        }
        if self.send_failing {
            self.say("gpsfeed: sending again".to_string());
        }
        self.send_failing = false;
        self.sent += 1;
        self.last_sample = now;
        if self.silent_warned {
            self.say("gpsfeed: samples are flowing again".to_string());
            self.silent_warned = false;
        }
        if self.verbose > 0 {
            let n = self.sent;
            self.say(format!("sample {n} ({from}) offset {offset:+.6} leap {leap}"));
        }
    }

    fn two(s: &str, at: usize) -> Option<i32> {
        let t = s.get(at..at + 2)?;
        if t.bytes().all(|c| c.is_ascii_digit()) { t.parse().ok() } else { None }
    }

    fn frac_of(s: &str) -> f64 {
        s.find('.').and_then(|i| s[i..].parse::<f64>().ok()).unwrap_or(0.0)
    }

    fn sentence(&mut self, text: &str, arrival: Arrival, now: f64) {
        if !nmea_checksum_ok(text) {
            if self.verbose > 1 {
                self.say(format!("bad checksum: {text}"));
            }
            return;
        }
        let body = &text[1..text.rfind('*').unwrap()];
        let f: Vec<&str> = body.split(',').take(24).collect();
        if f.len() < 3 || f[0].len() != 5 {
            return;
        }
        let kind = &f[0][2..];
        if kind == "RMC" {
            if !f[2].starts_with('A') {
                return;
            }
            self.last_good = now;
            // Fallback: RMC carries the date and time too, used only when no ZDA has been used for 3 s.
            if f.len() < 10 || now - self.last_zda < 3.0 {
                return;
            }
            if let (Some(hh), Some(mm), Some(ss), Some(d), Some(mo), Some(y)) =
                (Self::two(f[1], 0), Self::two(f[1], 2), Self::two(f[1], 4), Self::two(f[9], 0), Self::two(f[9], 2), Self::two(f[9], 4))
            {
                if !self.rmc_noted {
                    self.rmc_noted = true;
                    self.say("gpsfeed: no ZDA is arriving; taking the time from RMC".to_string());
                }
                self.emit(2000 + y, mo, d, hh, mm, ss, Self::frac_of(f[1]), true, arrival, "RMC", now);
            }
            return;
        }
        if kind != "ZDA" || f.len() < 5 {
            return;
        }
        let (hh, mm, ss) = match (Self::two(f[1], 0), Self::two(f[1], 2), Self::two(f[1], 4)) {
            (Some(a), Some(b), Some(c)) => (a, b, c),
            _ => return,
        };
        let fix_ok = now - self.last_good < 2.0;
        if fix_ok {
            self.last_zda = now;
        }
        let num = |s: &str| s.trim().parse::<i32>().unwrap_or(0);
        self.emit(num(f[4]), num(f[3]), num(f[2]), hh, mm, ss, Self::frac_of(f[1]), fix_ok, arrival, "ZDA", now);
    }

    /// UBX-NAV-PVT (M8, 92 bytes).
    fn pvt(&mut self, pl: &[u8], arrival: Arrival, now: f64) {
        let year = pl[4] as i32 | (pl[5] as i32) << 8;
        let nano = i32::from_le_bytes([pl[16], pl[17], pl[18], pl[19]]);
        let time_ok = pl[11] & 0x03 == 0x03;
        let fix_ok = time_ok && pl[21] & 0x01 != 0 && pl[20] >= 2;
        self.emit(year, pl[6] as i32, pl[7] as i32, pl[8] as i32, pl[9] as i32, pl[10] as i32, nano as f64 / 1e9, fix_ok, arrival, "PVT", now);
    }

    /// Bytes are arriving but none of it has been valid NMEA or UBX for 10 s: the usual cause is the wrong baud rate.  (No
    /// bytes at all is a dead receiver or UART, and valid messages without samples is a fix or settings problem: neither
    /// is a rate problem.)
    pub fn garbled(&self, now: f64) -> bool {
        let reference = self.last_valid.max(self.opened_at);
        now - reference >= 10.0 && self.last_byte > reference
    }

    fn mark_valid(&mut self, now: f64) {
        self.last_valid = now;
        if self.garbled_warned {
            let b = self.baud;
            self.say(format!("gpsfeed: valid data again at {b} baud"));
            self.garbled_warned = false;
        }
    }

    /// Says once when nothing has been sent for 10 s although the port is open: the usual cause is a receiver that is not
    /// sending the sentences (or the UBX message) the chosen source needs, and chrony would otherwise just see a dead
    /// source.  Call it regularly.
    pub fn check_silence(&mut self, now: f64) {
        if self.garbled(now) {
            // a rate problem, not a settings problem: say that instead (with -a the caller says it when it searches)
            if !self.garbled_warned && !self.autobaud {
                let b = self.baud;
                self.say(format!("gpsfeed: data is arriving at {b} baud but none of it is valid NMEA or UBX: wrong baud rate? (see -a)"));
                self.garbled_warned = true;
            }
            return;
        }
        if self.silent_warned || self.send_failing || now - self.last_sample < 10.0 {
            return;
        }
        self.silent_warned = true;
        if self.use_ubx {
            self.say("gpsfeed: no sample sent for 10 s: no UBX-NAV-PVT with a valid fix is arriving".to_string());
        } else {
            self.say("gpsfeed: no sample sent for 10 s: no RMC with a valid fix is arriving; enable NMEA RMC (ZDA is optional) in gpsctl.conf, or set [gpsfeed] source = ubx".to_string());
        }
    }

    /// One byte from the port.  `arrival` is the system time now, `now` a monotonic clock in seconds.
    pub fn byte(&mut self, c: u8, arrival: Arrival, now: f64) {
        self.last_byte = now;
        if self.ubx.active() {
            // inside a UBX frame: these bytes are not NMEA
            if self.ubx.feed(c) {
                self.mark_valid(now);
                if self.ubx.cls == 0x06 && self.ubx.id == 0x01 && self.ubx.len == 8 && self.pvt_state == 1
                    && self.ubx.payload[0] == 0x01 && self.ubx.payload[1] == 0x07
                {
                    let orig = self.ubx.payload[2 + self.pvt_port];
                    self.pvt_orig = Some(orig);
                    self.pvt_state = 2;
                    if self.verbose > 0 {
                        if orig == 0 {
                            self.say("gpsfeed: UBX-NAV-PVT was off (it will be switched off again on exit)".to_string());
                        } else {
                            self.say(format!("gpsfeed: UBX-NAV-PVT was already on (rate {orig}; it will be left as it was)"));
                        }
                    }
                }
                if self.ubx.cls == 0x01 {
                let len = self.ubx.len;
                let payload = self.ubx.payload;
                if self.ubx.id == 0x26 {
                    if self.verbose > 1 && len == 24 {
                        let tto = i32::from_le_bytes([payload[12], payload[13], payload[14], payload[15]]);
                        self.say(format!(
                            "gpsfeed: NAV-TIMELS: current {} s, next change {} s in {} s, valid 0x{:02x}",
                            payload[9] as i8, payload[11] as i8, tto, payload[23]
                        ));
                    }
                    if let Some(l) = leap_from_timels(&payload[..len]) {
                        if self.verbose > 0 && l != self.leap {
                            self.say(format!("gpsfeed: leap indicator now {l}"));
                        }
                        self.leap = l;
                        self.leap_until = now + 120.0;
                    }
                } else if self.ubx.id == 0x07 && len == 92 && self.use_ubx {
                    self.pvt(&payload[..len], arrival, now);
                }
                }
            }
            return;
        }
        if c == 0xB5 {
            self.ubx.start();
            self.line.clear();
            return;
        }
        if c == b'$' {
            self.line.clear();
            self.overflow = false;
        }
        if c == b'\r' || c == b'\n' {
            if !self.line.is_empty() && !self.overflow {
                let text = String::from_utf8_lossy(&self.line).into_owned();
                if nmea_checksum_ok(&text) {
                    self.mark_valid(now);
                }
                if !self.use_ubx {
                    self.sentence(&text, arrival, now);
                }
            }
            self.line.clear();
        } else if self.line.len() < 255 {
            self.line.push(c);
        } else {
            self.overflow = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    fn nmea(body: &str) -> Vec<u8> {
        let x = body.bytes().fold(0u8, |a, c| a ^ c);
        format!("${body}*{x:02X}\r\n").into_bytes()
    }

    fn ubx_frame(cls: u8, id: u8, body: &[u8]) -> Vec<u8> {
        frame(cls, id, body)
    }

    // 2026-12-10 10:00:00 UTC
    const T0: i64 = 1_796_896_800;

    fn feed_with(verbose: u32) -> (Feed, Rc<RefCell<Vec<Sample>>>) {
        let got: Rc<RefCell<Vec<Sample>>> = Rc::new(RefCell::new(Vec::new()));
        let g = got.clone();
        let mut f = Feed::new("/x", Box::new(move |s| { g.borrow_mut().push(s.clone()); Ok(()) }));
        f.verbose = verbose;
        f.reset(0.0);
        (f, got)
    }

    fn run(f: &mut Feed, bytes: &[u8], arrival: Arrival, now: f64) {
        for &b in bytes {
            f.byte(b, arrival, now);
        }
    }

    /// RMC (status A) and ZDA for the second 10:00:00 + k on 2026-12-10.
    fn rmc_k(k: i64) -> Vec<u8> {
        nmea(&format!("GNRMC,10{:02}{:02}.00,A,5100.0,N,00100.0,W,0.0,0.0,101226,,,A", k / 60, k % 60))
    }
    fn zda_k(k: i64) -> Vec<u8> {
        nmea(&format!("GNZDA,10{:02}{:02}.00,10,12,2026,00,00", k / 60, k % 60))
    }

    fn at(sec: i64, usec: i64) -> Arrival {
        Arrival { sec, usec }
    }

    #[test]
    fn timegm_matches_known_dates() {
        assert_eq!(timegm(1970, 1, 1, 0, 0, 0), 0);
        assert_eq!(timegm(2026, 12, 10, 10, 0, 0), T0);
        assert_eq!(timegm(2024, 2, 29, 12, 0, 0), 1_709_208_000);
        // seconds = 60 carries over
        assert_eq!(timegm(2016, 12, 31, 23, 59, 60), timegm(2017, 1, 1, 0, 0, 0));
    }

    #[test]
    fn checksum() {
        let good = String::from_utf8(nmea("GNZDA,100000.00,10,12,2026,00,00")).unwrap();
        assert!(nmea_checksum_ok(good.trim_end()));
        let bad = good.trim_end().replace("*", "*0").to_string();
        assert!(!nmea_checksum_ok(&bad)); // three hex digits
        assert!(!nmea_checksum_ok("$GNZDA,1*00"));
        assert!(!nmea_checksum_ok("GNZDA,1*00"));
        assert!(!nmea_checksum_ok("$GNZDA,1"));
    }

    #[test]
    fn a_zda_with_a_fix_makes_one_sample() {
        let (mut f, got) = feed_with(0);
        run(&mut f, &nmea("GNRMC,100000.00,A,5100.0,N,00100.0,W,0.0,0.0,101226,,,A"), at(T0, 40_000), 1.0);
        run(&mut f, &nmea("GNZDA,100000.00,10,12,2026,00,00"), at(T0, 41_000), 1.0);
        let s = got.borrow();
        assert_eq!(s.len(), 1);
        assert_eq!((s[0].tv_sec, s[0].tv_usec, s[0].leap), (T0, 41_000, 0));
        assert!((s[0].offset + 0.041).abs() < 1e-6); // f64 at 1.8e9 s resolves about 0.2 us
    }

    #[test]
    fn no_fix_or_a_bad_checksum_makes_no_sample() {
        let (mut f, got) = feed_with(1);
        run(&mut f, &nmea("GNRMC,100000.00,V,,,,,,,101226,,,N"), at(T0, 40_000), 1.0);
        run(&mut f, &nmea("GNZDA,100000.00,10,12,2026,00,00"), at(T0, 41_000), 1.0);
        assert!(got.borrow().is_empty());
        assert_eq!(f.messages, vec!["skipped ZDA: no valid fix".to_string()]);
        let mut bad = nmea("GNZDA,100000.00,10,12,2026,00,00");
        let n = bad.len();
        bad[n - 4] = if bad[n - 4] == b'0' { b'1' } else { b'0' };
        run(&mut f, &nmea("GNRMC,100000.00,A,5100.0,N,00100.0,W,0.0,0.0,101226,,,A"), at(T0, 40_000), 2.0);
        run(&mut f, &bad, at(T0 + 1, 41_000), 2.0);
        assert!(got.borrow().is_empty());
    }

    #[test]
    fn a_fix_older_than_two_seconds_is_not_enough() {
        let (mut f, got) = feed_with(0);
        run(&mut f, &nmea("GNRMC,100000.00,A,5100.0,N,00100.0,W,0.0,0.0,101226,,,A"), at(T0, 0), 1.0);
        run(&mut f, &nmea("GNZDA,100000.00,10,12,2026,00,00"), at(T0, 41_000), 3.5);
        assert!(got.borrow().is_empty());
    }

    #[test]
    fn rmc_stands_in_when_zda_is_off_but_not_while_zda_is_flowing() {
        let (mut f, got) = feed_with(0);
        // ZDA flowing: RMC adds nothing
        for k in 0..4 {
            let now = 1.0 + k as f64;
            run(&mut f, &rmc_k(k), at(T0 + k, 40_000), now);
            run(&mut f, &zda_k(k), at(T0 + k, 41_000), now);
        }
        assert_eq!(got.borrow().len(), 4);
        // ZDA stops: after 3 s of silence RMC takes over
        let (mut f, got) = feed_with(0);
        for k in 0..6 {
            let now = 0.5 + k as f64;
            run(&mut f, &rmc_k(k), at(T0 + k, 40_000), now);
        }
        // reset() at t = 0: RMC at 0.5, 1.5, 2.5 are within 3 s; 3.5, 4.5, 5.5 produce samples
        assert_eq!(got.borrow().len(), 3);
        assert!((got.borrow()[0].offset + 0.04).abs() < 1e-6);
        // said once, when the fallback was first used
        assert_eq!(f.messages, vec!["gpsfeed: no ZDA is arriving; taking the time from RMC".to_string()]);
    }

    #[test]
    fn leap_second_60_is_accepted() {
        let (mut f, got) = feed_with(0);
        let t = timegm(2016, 12, 31, 23, 59, 60); // the second 23:59:60 itself
        run(&mut f, &nmea("GNRMC,235960.00,A,5100.0,N,00100.0,W,0.0,0.0,311216,,,A"), at(t, 0), 1.0);
        run(&mut f, &nmea("GNZDA,235960.00,31,12,2016,00,00"), at(t, 40_000), 1.0);
        // year 2016 is before the 2020 sanity limit, so nothing is sent; use a plausible date instead
        assert!(got.borrow().is_empty());
        let t = timegm(2026, 12, 31, 23, 59, 60);
        run(&mut f, &nmea("GNRMC,235960.00,A,5100.0,N,00100.0,W,0.0,0.0,311226,,,A"), at(t, 0), 2.0);
        run(&mut f, &nmea("GNZDA,235960.00,31,12,2026,00,00"), at(t, 40_000), 2.0);
        assert_eq!(got.borrow().len(), 1);
    }

    fn pvt_body(fix: u8, flags: u8, valid: u8, nano: i32) -> Vec<u8> {
        let mut pl = vec![0u8; 92];
        pl[4..6].copy_from_slice(&2026u16.to_le_bytes());
        pl[6] = 12;
        pl[7] = 10;
        pl[8] = 10;
        pl[9] = 0;
        pl[10] = 0;
        pl[11] = valid;
        pl[16..20].copy_from_slice(&nano.to_le_bytes());
        pl[20] = fix;
        pl[21] = flags;
        pl
    }

    #[test]
    fn ubx_source_uses_nav_pvt_and_ignores_nmea() {
        let (mut f, got) = feed_with(0);
        f.use_ubx = true;
        // a stray NMEA pair is ignored
        run(&mut f, &nmea("GNRMC,100000.00,A,5100.0,N,00100.0,W,0.0,0.0,101226,,,A"), at(T0, 0), 1.0);
        run(&mut f, &nmea("GNZDA,100000.00,10,12,2026,00,00"), at(T0, 41_000), 1.0);
        assert!(got.borrow().is_empty());
        run(&mut f, &ubx_frame(1, 7, &pvt_body(3, 1, 0x07, -350)), at(T0, 45_000), 1.0);
        assert_eq!(got.borrow().len(), 1);
        assert!((got.borrow()[0].offset - (-0.045 - 350e-9)).abs() < 1e-6);
        // no fix, or time not valid: skipped
        run(&mut f, &ubx_frame(1, 7, &pvt_body(0, 0, 0x07, 0)), at(T0 + 1, 45_000), 2.0);
        run(&mut f, &ubx_frame(1, 7, &pvt_body(3, 1, 0x01, 0)), at(T0 + 1, 45_000), 2.0);
        assert_eq!(got.borrow().len(), 1);
    }

    #[test]
    fn nmea_source_ignores_nav_pvt() {
        let (mut f, got) = feed_with(0);
        run(&mut f, &ubx_frame(1, 7, &pvt_body(3, 1, 0x07, 0)), at(T0, 45_000), 1.0);
        assert!(got.borrow().is_empty());
    }

    fn timels_body(ls_change: i8, tto: i32, valid: u8) -> Vec<u8> {
        let mut pl = vec![0u8; 24];
        pl[0..4].copy_from_slice(b"$\r\n\xb5"); // bytes that would break an NMEA-only reader
        pl[5..8].copy_from_slice(b"$\r\n");
        pl[8] = 3;
        pl[9] = 18;
        pl[10] = 2;
        pl[11] = ls_change as u8;
        pl[12..16].copy_from_slice(&tto.to_le_bytes());
        pl[23] = valid;
        pl
    }

    #[test]
    fn leap_indicator_from_timels() {
        assert_eq!(leap_from_timels(&timels_body(1, 3600, 3)), Some(1));
        assert_eq!(leap_from_timels(&timels_body(-1, 3600, 3)), Some(2));
        assert_eq!(leap_from_timels(&timels_body(1, 40_000_000, 3)), Some(0)); // too far away
        assert_eq!(leap_from_timels(&timels_body(1, -5, 3)), Some(0)); // already past
        assert_eq!(leap_from_timels(&timels_body(0, 0, 3)), Some(0));
        assert_eq!(leap_from_timels(&timels_body(1, 3600, 1)), Some(0)); // timing not valid
        assert_eq!(leap_from_timels(&[0u8; 20]), None);
    }

    #[test]
    fn samples_carry_the_leap_indicator_for_two_minutes() {
        let (mut f, got) = feed_with(0);
        run(&mut f, &ubx_frame(1, 0x26, &timels_body(1, 3600, 3)), at(T0, 0), 10.0);
        let send = |f: &mut Feed, now: f64, k: i64| {
            run(f, &rmc_k(k), at(T0 + k, 40_000), now);
            run(f, &zda_k(k), at(T0 + k, 41_000), now);
        };
        let mut leaps = Vec::new();
        for k in 0..122 {
            send(&mut f, 11.0 + k as f64, k); // one second apart, as a receiver sends them
            if k == 0 || k == 118 || k == 121 {
                leaps.push(got.borrow().last().unwrap().leap);
            }
        }
        // the answer arrived at 10.0 and is trusted for 120 s: still used at 129.0 (k = 118), not at 132.0 (k = 121)
        assert_eq!(leaps, vec![1, 1, 0]);
    }

    #[test]
    fn the_timels_payload_does_not_disturb_nmea() {
        let (mut f, got) = feed_with(0);
        let mut stream = nmea("GNRMC,100000.00,A,5100.0,N,00100.0,W,0.0,0.0,101226,,,A");
        stream.extend(ubx_frame(1, 0x26, &timels_body(0, 0, 3)));
        stream.extend(nmea("GNZDA,100000.00,10,12,2026,00,00"));
        run(&mut f, &stream, at(T0, 41_000), 1.0);
        assert_eq!(got.borrow().len(), 1);
    }

    #[test]
    fn a_bad_ubx_checksum_is_dropped_and_parsing_recovers() {
        let (mut f, got) = feed_with(0);
        f.use_ubx = true;
        let mut bad = ubx_frame(1, 7, &pvt_body(3, 1, 0x07, 0));
        let n = bad.len();
        bad[n - 1] ^= 0xFF;
        run(&mut f, &bad, at(T0, 45_000), 1.0);
        assert!(got.borrow().is_empty());
        run(&mut f, &ubx_frame(1, 7, &pvt_body(3, 1, 0x07, 0)), at(T0, 45_000), 1.0);
        assert_eq!(got.borrow().len(), 1);
    }

    #[test]
    fn a_failing_sink_is_reported_once_and_recovery_is_noted() {
        let fail = Rc::new(RefCell::new(true));
        let fl = fail.clone();
        let mut f = Feed::new("/run/x.sock", Box::new(move |_| {
            if *fl.borrow() { Err(io::Error::from(io::ErrorKind::ConnectionRefused)) } else { Ok(()) }
        }));
        f.reset(0.0);
        let one = |f: &mut Feed, k: i64| {
            run(f, &rmc_k(k), at(T0 + k, 40_000), 1.0);
            run(f, &zda_k(k), at(T0 + k, 41_000), 1.0);
        };
        one(&mut f, 0);
        one(&mut f, 1);
        assert_eq!(f.messages.len(), 1);
        assert!(f.messages[0].starts_with("gpsfeed: cannot send to /run/x.sock: "));
        assert!(f.messages[0].ends_with("(will keep trying)"));
        *fail.borrow_mut() = false;
        one(&mut f, 2);
        assert_eq!(f.messages.last().unwrap(), "gpsfeed: sending again");
        assert_eq!(f.sent, 1);
    }

    #[test]
    fn silence_is_reported_once_and_the_recovery_noted() {
        let (mut f, got) = feed_with(0);
        f.check_silence(9.0);
        assert!(f.messages.is_empty());
        f.check_silence(10.5);
        f.check_silence(20.0);
        assert_eq!(f.messages.len(), 1);
        assert!(f.messages[0].starts_with("gpsfeed: no sample sent for 10 s: no RMC with a valid fix"));
        run(&mut f, &rmc_k(0), at(T0, 40_000), 21.0);
        run(&mut f, &zda_k(0), at(T0, 41_000), 21.0);
        assert!(!got.borrow().is_empty()); // (the RMC itself already counts: no ZDA for over 3 s)
        assert_eq!(f.messages.last().unwrap(), "gpsfeed: samples are flowing again");
        // UBX mode says so in its own words
        let (mut u, _) = feed_with(0);
        u.use_ubx = true;
        u.check_silence(11.0);
        assert_eq!(u.messages[0], "gpsfeed: no sample sent for 10 s: no UBX-NAV-PVT with a valid fix is arriving");
        // a failing sink is already reported, so silence is not added to it
        let mut s = Feed::new("/x", Box::new(|_| Err(io::Error::from(io::ErrorKind::ConnectionRefused))));
        s.reset(0.0);
        run(&mut s, &rmc_k(0), at(T0, 40_000), 1.0);
        run(&mut s, &zda_k(0), at(T0, 41_000), 1.0);
        s.messages.clear();
        s.check_silence(30.0);
        assert!(s.messages.is_empty());
    }

    #[test]
    fn sample_encoding_is_chrony_sock_sample() {
        let b = Sample { tv_sec: 5, tv_usec: 6, offset: -0.5, leap: 1 }.encode();
        if cfg!(target_pointer_width = "64") {
            assert_eq!(b.len(), 40);
            assert_eq!(&b[0..8], &5i64.to_ne_bytes());
            assert_eq!(&b[8..16], &6i64.to_ne_bytes());
            assert_eq!(&b[16..24], &(-0.5f64).to_ne_bytes());
            assert_eq!(&b[24..28], &0i32.to_ne_bytes());
            assert_eq!(&b[28..32], &1i32.to_ne_bytes());
            assert_eq!(&b[36..40], &SOCK_MAGIC.to_ne_bytes());
        }
    }

    fn args(a: &[&str]) -> Parsed {
        parse_args(&a.iter().map(|s| s.to_string()).collect::<Vec<_>>())
    }

    #[test]
    fn the_query_port_option_has_short_long_and_prefix_spellings() {
        let want = |p: &str| Parsed::Run(Args { query: Some(p.into()), ..Args::default() });
        assert_eq!(args(&["-q", "/run/f.tty"]), want("/run/f.tty"));
        assert_eq!(args(&["-q/run/f.tty"]), want("/run/f.tty"));
        assert_eq!(args(&["--query-port=/run/f.tty"]), want("/run/f.tty"));
        assert_eq!(args(&["--query", "/run/f.tty"]), want("/run/f.tty"));
        assert!(matches!(args(&["-q"]), Parsed::Usage(_)));
    }

    #[test]
    fn the_baud_rate_must_be_a_whole_number_and_a_standard_rate() {
        for ok in ["4800", "9600", "115200", "921600", "+9600"] {
            assert!(matches!(args(&["-B", ok]), Parsed::Run(_)), "{ok}");
        }
        for bad in ["abc", "57600x", "12345", "0", "-5", "", " 9600", "99999999999"] {
            match args(&["-B", bad]) {
                Parsed::Usage(m) => assert!(m.contains(&format!("the specified baud rate (\"{bad}\") is not a valid one")), "{m}"),
                other => panic!("{bad:?} gave {other:?}"),
            }
        }
    }

    #[test]
    fn the_command_line_accepts_the_getopt_spellings() {
        let want = Parsed::Run(Args { baud: Some(57600), conf: Some("/x.conf".into()), socket: Some("/s".into()), query: None, verbose: 2, autobaud: false, validate: false, validate_file: None });
        assert_eq!(args(&["-B", "57600", "-c", "/x.conf", "-s", "/s", "-v", "-v"]), want);
        assert_eq!(args(&["-B57600", "-c/x.conf", "-s/s", "-vv"]), want);
        assert_eq!(args(&["--baud=57600", "--config", "/x.conf", "--socket=/s", "--verbose", "-v"]), want);
        assert_eq!(args(&["--bau", "57600", "--conf=/x.conf", "--sock", "/s", "--verb", "-v"]), want);
        assert_eq!(args(&[]), Parsed::Run(Args::default()));
        // -a, alone or clustered, and its long form
        assert_eq!(args(&["-a"]), Parsed::Run(Args { autobaud: true, ..Args::default() }));
        assert_eq!(args(&["--autobaud", "-B", "9600"]), Parsed::Run(Args { autobaud: true, baud: Some(9600), ..Args::default() }));
        assert_eq!(args(&["-avB9600"]), Parsed::Run(Args { autobaud: true, verbose: 1, baud: Some(9600), ..Args::default() }));
    }

    #[test]
    fn help_and_version_end_the_parse() {
        assert_eq!(args(&["-h"]), Parsed::Help);
        assert_eq!(args(&["--help"]), Parsed::Help);
        assert_eq!(args(&["-V"]), Parsed::Version);
        assert_eq!(args(&["--version"]), Parsed::Version);
        assert_eq!(args(&["-v", "--vers", "--bogus"]), Parsed::Version);
        assert_eq!(args(&["-vh"]), Parsed::Help);
    }

    #[test]
    fn bad_command_lines_are_usage_errors() {
        for bad in [&["--bogus"][..], &["-x"], &["-B"], &["--baud"], &["-B", "fast"], &["--verbose=1"], &["extra"], &["--ver"], &["--", "x"]] {
            assert!(matches!(args(bad), Parsed::Usage(_)), "{bad:?}");
        }
        assert_eq!(args(&["--"]), Parsed::Run(Args::default()));
        assert_eq!(args(&["--bogus"]), Parsed::Usage("gpsfeed: unrecognized option '--bogus'".into()));
    }

    #[test]
    fn the_help_text_names_every_option() {
        for o in ["-a, --autobaud", "-B, --baud", "-c, --config", "-s, --socket", "-v, --verbose", "-V, --version", "-h, --help"] {
            assert!(HELP.contains(o), "{o}");
        }
    }

    #[test]
    fn the_detector_accepts_valid_messages_only() {
        let feed_all = |bytes: &[u8]| {
            let mut d = Detector::new();
            bytes.iter().filter(|&&b| d.byte(b)).count()
        };
        assert_eq!(feed_all(&rmc_k(0)), 1);
        assert_eq!(feed_all(&ubx_frame(1, 7, &pvt_body(3, 1, 0x07, 0))), 1);
        assert_eq!(feed_all(&ubx_frame(5, 1, &[6, 1])), 1); // an ACK is a valid frame too
        let mut bad = rmc_k(0);
        let n = bad.len();
        bad[n - 4] = if bad[n - 4] == b'0' { b'1' } else { b'0' };
        assert_eq!(feed_all(&bad), 0);
        assert_eq!(feed_all(&(0..=255u8).filter(|&b| b != b'$' && b != 0xB5).cycle().take(2000).collect::<Vec<_>>()), 0);
        let mut mixed = vec![0x55, 0x00, 0xFF];
        mixed.extend(rmc_k(1));
        mixed.extend(ubx_frame(1, 7, &pvt_body(3, 1, 0x07, 0)));
        assert_eq!(feed_all(&mixed), 2);
    }

    #[test]
    fn rates_come_first_then_the_standard_ones_from_the_top() {
        assert_eq!(rates_to_try(115_200, 9_600, 921_600), vec![115_200, 921_600, 460_800, 230_400, 57_600, 38_400, 19_200, 9_600]);
        assert_eq!(rates_to_try(0, 9_600, 115_200), vec![115_200, 57_600, 38_400, 19_200, 9_600]);
        assert_eq!(rates_to_try(4_800, 9_600, 38_400), vec![4_800, 38_400, 19_200, 9_600]); // -B is tried even outside the range
    }

    #[test]
    fn garbled_means_bytes_without_valid_messages_for_10_s() {
        let (mut f, _) = feed_with(0); // reset at 0.0
        f.baud = 115_200;
        let junk = |f: &mut Feed, now: f64| run(f, &[0x55, 0x80, 0x13], at(T0, 0), now);
        assert!(!f.garbled(20.0)); // silence is not garbled
        junk(&mut f, 1.0);
        assert!(!f.garbled(9.0));
        assert!(f.garbled(11.0));
        // the warning names the rate, once; with -a the caller speaks instead
        f.check_silence(11.0);
        f.check_silence(12.0);
        assert_eq!(f.messages, vec!["gpsfeed: data is arriving at 115200 baud but none of it is valid NMEA or UBX: wrong baud rate? (see -a)".to_string()]);
        // and it replaces the "no sample" message instead of adding to it
        assert!(!f.messages.iter().any(|m| m.contains("no sample sent")));
        // valid data ends it
        run(&mut f, &rmc_k(0), at(T0, 0), 12.5);
        assert!(!f.garbled(20.0)); // 7.5 s since the last valid message
        assert!(f.messages.iter().any(|m| m == "gpsfeed: valid data again at 115200 baud"));
        let (mut a, _) = feed_with(0);
        a.autobaud = true;
        run(&mut a, &[0x55, 0x80], at(T0, 0), 1.0);
        a.check_silence(11.0);
        assert!(a.messages.is_empty());
    }

    #[test]
    fn valid_messages_without_a_fix_are_not_garbled() {
        let (mut f, _) = feed_with(0);
        for k in 0..12 {
            run(&mut f, &nmea("GNRMC,100000.00,V,,,,,,,101226,,,N"), at(T0 + k, 0), 1.0 + k as f64);
        }
        assert!(!f.garbled(13.0));
        f.check_silence(13.0);
        assert!(f.messages[0].starts_with("gpsfeed: no sample sent for 10 s"));
    }

    #[test]
    fn pvt_rate_frames() {
        assert_eq!(pvt_rate(1), pvt_enable());
        assert_eq!(&pvt_rate(0)[..9], &[0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0x01, 0x07, 0x00]);
        assert_eq!(&pvt_rate_poll()[..8], &[0xB5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x01, 0x07]);
    }

    fn feed_with_answer(rate_uart1: u8, state: u8) -> Feed {
        let mut f = Feed::new("/nonexistent", Box::new(|_| Ok(())));
        f.use_ubx = true;
        f.verbose = 1;
        f.pvt_state = state;
        let mut body = vec![0x01, 0x07, 0, rate_uart1, 0, 0, 0, 0];
        body[2] = 0;
        let bytes = frame(0x06, 0x01, &body);
        for b in bytes {
            f.byte(b, Arrival { sec: 0, usec: 0 }, 1.0);
        }
        f
    }

    #[test]
    fn pvt_rate_answer_is_remembered_and_restored() {
        let mut f = feed_with_answer(0, 1);
        assert_eq!((f.pvt_state, f.pvt_orig), (2, Some(0)));
        assert!(f.messages.iter().any(|m| m.contains("was off")));
        assert!(pvt_restore(&f).is_none(), "nothing to restore until we have enabled it");
        f.pvt_enabled = true;
        assert_eq!(pvt_restore(&f).unwrap().0, pvt_rate(0));

        let mut g = feed_with_answer(5, 1);
        g.pvt_enabled = true;
        assert_eq!(pvt_restore(&g).unwrap().0, pvt_rate(5));

        let mut h = feed_with_answer(1, 1);
        h.pvt_enabled = true;
        assert!(pvt_restore(&h).is_none(), "already at the rate we set");
    }

    #[test]
    fn pvt_answer_is_ignored_unless_asked_for_and_unknown_means_leave_it() {
        let mut f = feed_with_answer(0, 0); // never asked: the answer is not ours
        assert_eq!((f.pvt_state, f.pvt_orig), (0, None));
        f.pvt_enabled = true;
        f.pvt_state = 2; // gave up waiting
        assert!(pvt_restore(&f).is_none());
    }

    #[test]
    fn request_frames() {
        assert_eq!(timels_poll(), vec![0xB5, 0x62, 0x01, 0x26, 0x00, 0x00, 0x27, 0x76]);
        assert_eq!(pvt_enable(), vec![0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0x01, 0x07, 0x01, 0x13, 0x51]);
    }
}
