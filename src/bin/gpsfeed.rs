//! gpsfeed: feeds chrony's SOCK refclock from the receiver's NMEA or UBX time messages, so gpsd is not
//! needed.  The Rust twin of gpsfeed.c: `gpsfeed [-B baud] [-c conf] [-s socket] [-v] [-V] [-h]` (see `gpsfeed --help`).
//!
//! Configuration (gpsctl.conf; the file is /etc/gpsctl.conf, or $GPSCTL_CONF, or -c): `[gpsctl] port`, and
//! `[gpsfeed] socket`, `leap` (yes/no), `source` (nmea or ubx).  Run it as root: chrony's socket is root-only.
use gpsctl_rs::config::Config;
use gpsctl_rs::cli::{default_config_path, version_text_for};
use gpsctl_rs::gpsfeed::{parse_args, pvt_rate, pvt_rate_poll, pvt_restore, rates_to_try, timels_poll, Arrival, Detector, Feed, Parsed, HELP};
use gpsctl_rs::queryport::QueryPort;
use gpsctl_rs::serial::{SttyPort, Transport};
use std::os::unix::net::UnixDatagram;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

fn main() {
    std::process::exit(run());
}

/// Set by SIGTERM or SIGINT: `run` then returns instead of the process dying, so that the query port's link is removed.
static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_sig: i32) {
    STOP.store(true, Ordering::SeqCst);
}

fn catch_signals() {
    extern "C" {
        fn signal(sig: i32, handler: usize) -> usize;
    }
    unsafe {
        signal(2, on_signal as *const () as usize); // SIGINT
        signal(15, on_signal as *const () as usize); // SIGTERM
    }
}

/// $GPSCTL_TRACE, as in the C gpsfeed: it traces the host's baud rate changes and receive buffer flushes (not the data).
fn trace(event: &str) {
    static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
    if gpsctl_rs::serial::tracing() {
        eprintln!("[{:8.3}] {event}", START.get_or_init(Instant::now).elapsed().as_secs_f64());
    }
}

fn set_baud(serial: &mut SttyPort, baud: u32) -> Result<(), String> {
    serial.set_baud(baud)?;
    trace(&format!("set host baud {baud}"));
    Ok(())
}

/// Sleeps `secs`, in 100 ms steps so that a signal ends it promptly.
fn pause_s(secs: f64) {
    for _ in 0..(secs * 10.0) as u32 {
        if STOP.load(Ordering::SeqCst) {
            return;
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// Listens at `baud` for up to `ms` and says whether a checksum-valid NMEA sentence or UBX frame came through.
fn listen_at_rate(serial: &mut SttyPort, baud: u32, ms: u64, poll: bool) -> bool {
    if set_baud(serial, baud).is_err() {
        return false;
    }
    trace("flush receive buffer"); // (set_baud has done it)
    if poll {
        let _ = serial.write_all(&pvt_rate_poll());
    }
    let mut det = Detector::new();
    let end = Instant::now() + Duration::from_millis(ms);
    while Instant::now() < end {
        match serial.read_byte(Duration::from_millis(100)) {
            Ok(Some(b)) => {
                if det.byte(b) {
                    return true;
                }
            }
            Ok(None) => {}
            Err(_) => return false,
        }
    }
    false
}

/// Tries `first`, then the standard rates from the top; the port is left at the rate that has valid data, or at the last
/// one tried.  Nothing is sent while looking, with one exception: with source = ubx the receiver may have NMEA off and say
/// nothing until asked, so a start-up search sends one read-only poll (`poll`) at the first, expected, rate only.
fn find_rate(serial: &mut SttyPort, first: u32, min: u32, max: u32, verbose: u32, poll: bool) -> Option<u32> {
    for b in rates_to_try(first, min, max) {
        if verbose > 0 {
            eprintln!("gpsfeed: listening at {b} baud");
        }
        if listen_at_rate(serial, b, 1500, poll && b == first) {
            return Some(b);
        }
    }
    None
}

fn run() -> i32 {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let args = match parse_args(&argv) {
        Parsed::Run(a) => a,
        Parsed::Help => {
            print!("{HELP}");
            return 0;
        }
        Parsed::Version => {
            print!("{}", version_text_for("gpsfeed"));
            return 0;
        }
        Parsed::Usage(msg) => {
            eprintln!("{msg}\ntry gpsfeed --help");
            return 2;
        }
    };
    let conf_file = args.conf.clone().unwrap_or_else(default_config_path);
    if args.validate {
        if args.baud.is_some() || args.socket.is_some() || args.query.is_some() || args.verbose > 0 || args.autobaud {
            eprintln!("gpsfeed: --validate only checks the configuration file (-c names it), so it can't be used with other options");
            return 2;
        }
        if args.validate_file.is_some() && args.conf.is_some() && args.validate_file != args.conf {
            eprintln!("gpsfeed: --validate=<file> and -c, --config name different files; give one of them");
            return 2;
        }
        let (report, status) = gpsctl_rs::confcheck::validate_file(args.validate_file.as_deref().unwrap_or(&conf_file), true);
        print!("{report}");
        return status;
    }
    let sock_override = args.socket;
    let query_override = args.query;
    let verbose: u32 = args.verbose;
    let autobaud = args.autobaud;

    let text = match std::fs::read(&conf_file) {
        Ok(t) => String::from_utf8_lossy(&t).into_owned(),
        Err(_) => {
            eprintln!("gpsfeed: cannot read {conf_file}");
            return 1;
        }
    };
    if !gpsctl_rs::config::report_syntax_errors(&conf_file, &text) {
        eprintln!("gpsfeed: cannot read {conf_file}");
        return 1;
    }
    let cfg = Config::parse_ini(&text);
    let port = cfg.get("gpsctl:port").unwrap_or("/dev/serial0").to_string();
    let sock_path = sock_override.unwrap_or_else(|| cfg.get("gpsfeed:socket").unwrap_or("/var/run/chrony.clk.ttyAMA0.sock").to_string());
    let mut warn = Vec::new();
    // -B, else the rate gpsctl keeps the receiver at ("baud rate": 0 or no entry means no preference), else 115200
    let baud: u32 = args.baud.unwrap_or_else(|| match cfg.baud_or_none("gpsctl:baud rate", &mut warn) { 0 => 115200, b => b });
    let min_baud = cfg.baud("gpsctl:autobaud minimum", 9600, &mut warn);
    let max_baud = cfg.baud("gpsctl:autobaud maximum", 921_600, &mut warn);
    if autobaud && min_baud > max_baud {
        for w in &warn { eprintln!("Warning: {w}"); }
        eprintln!("gpsfeed: the minimum autobaud rate ({min_baud}) is above the maximum ({max_baud}): see [gpsctl] autobaud minimum and maximum");
        return 1;
    }
    let leap_enabled = cfg.bool("gpsfeed:leap", true, &mut warn);
    let source = cfg.get("gpsfeed:source").unwrap_or("nmea").to_string();
    let use_ubx = if source.eq_ignore_ascii_case("ubx") {
        true
    } else {
        if !source.eq_ignore_ascii_case("nmea") {
            warn.push(format!("gpsfeed: [gpsfeed] source = \"{source}\" is not nmea or ubx; using nmea"));
        }
        false
    };
    for w in &warn {
        // (the configuration readers' complaints are "Warning: ..."; gpsfeed's own begin with its name)
        if w.starts_with("gpsfeed:") { eprintln!("{w}"); } else { eprintln!("Warning: {w}"); }
    }

    // the query port: -q, else [gpsfeed] query port (empty or missing: none)
    let query_path = query_override.or_else(|| cfg.get("gpsfeed:query port").filter(|p| !p.is_empty()).map(|p| p.to_string()));
    let mut query = match &query_path {
        Some(p) => match QueryPort::open(p, &port, cfg.get("gpsfeed:query group")) {
            Ok((q, warning)) => {
                if let Some(w) = warning {
                    eprintln!("{w}");
                }
                eprintln!("gpsfeed: query port {p} (for gpsctl -p {p} -Q ...)");
                Some(q)
            }
            Err(e) => {
                eprintln!("gpsfeed: cannot make the query port {p} ({e}); continuing without it");
                None
            }
        },
        None => None,
    };

    let sock = match UnixDatagram::unbound() {
        Ok(s) => s,
        Err(e) => {
            eprintln!("gpsfeed: socket: {e}");
            return 1;
        }
    };
    let path = sock_path.clone();
    let mut feed = Feed::new(&sock_path, Box::new(move |s| sock.send_to(&s.encode(), &path).map(|_| ())));
    feed.verbose = verbose;
    feed.leap_enabled = leap_enabled;
    feed.use_ubx = use_ubx;
    feed.autobaud = autobaud;

    eprintln!(
        "gpsfeed: {port} at {baud} baud{} -> {sock_path}, leap info {}, time from {}",
        if autobaud { " (searching if needed)" } else { "" },
        if leap_enabled { "on" } else { "off" },
        if use_ubx { "UBX-NAV-PVT" } else { "NMEA" }
    );

    catch_signals();
    let start = Instant::now();
    let mono = || start.elapsed().as_secs_f64();
    let mut cur_baud = baud; // the rate that worked last (a reopened port starts there)
    let mut open_failed = false;
    while !STOP.load(Ordering::SeqCst) {
        let mut serial = match SttyPort::open_shared(&port, cur_baud) {
            Ok(p) => p,
            Err(e) => {
                if !open_failed {
                    eprintln!("gpsfeed: cannot open {port} ({e}), retrying every 2 s");
                }
                open_failed = true;
                pause_s(2.0);
                continue;
            }
        };
        if open_failed {
            eprintln!("gpsfeed: {port} opened again");
        }
        open_failed = false;
        serial.set_exclusive();
        if autobaud {
            match find_rate(&mut serial, cur_baud, min_baud, max_baud, verbose, use_ubx) {
                Some(found) => {
                    eprintln!("gpsfeed: receiver found at {found} baud{}", if found != baud { " (not the expected rate)" } else { "" });
                    cur_baud = found;
                }
                None => {
                    eprintln!("gpsfeed: no receiver data found from {min_baud} to {max_baud} baud; staying at {cur_baud} baud");
                    let _ = set_baud(&mut serial, cur_baud);
                }
            }
        }
        feed.reset(mono());
        feed.baud = cur_baud;
        feed.pvt_port = if port.contains("ACM") { 3 } else { 1 };
        let mut next_poll = 0.0;
        let mut next_sweep = 0.0;
        while !STOP.load(Ordering::SeqCst) {
            if autobaud && feed.garbled(mono()) && mono() >= next_sweep {
                eprintln!("gpsfeed: data at {cur_baud} baud is not valid NMEA or UBX; searching for the receiver's rate");
                match find_rate(&mut serial, cur_baud, min_baud, max_baud, verbose, false) { // (known wrong rate: no poll)
                    Some(found) => {
                        eprintln!("gpsfeed: receiver found at {found} baud");
                        cur_baud = found;
                        feed.reset(mono());
                        feed.baud = cur_baud;
                        next_poll = 0.0;
                    }
                    None => {
                        eprintln!("gpsfeed: no receiver data found from {min_baud} to {max_baud} baud; staying at {cur_baud} baud, trying again in 60 s");
                        let _ = set_baud(&mut serial, cur_baud);
                        next_sweep = mono() + 60.0;
                    }
                }
            }
            // requests are never sent while the data is garbled: at a wrong rate they only make frame errors
            if mono() >= next_poll && !feed.garbled(mono()) {
                let mut ok = true;
                let mut waiting = false; // the NAV-PVT rate answer is still awaited: ask nothing else yet
                next_poll = mono() + 30.0;
                if use_ubx {
                    if feed.pvt_state == 0 {
                        // first: what is the rate now?
                        ok &= serial.write_all(&pvt_rate_poll()).is_ok();
                        feed.pvt_state = 1;
                        feed.pvt_asked_at = mono();
                    }
                    if feed.pvt_state == 1 && mono() - feed.pvt_asked_at >= 1.5 {
                        // no answer: enable anyway, but do not switch it off later
                        if verbose > 0 {
                            eprintln!("gpsfeed: no answer to the UBX-NAV-PVT rate poll; it will be left on at exit");
                        }
                        feed.pvt_orig = None;
                        feed.pvt_state = 2;
                    }
                    if feed.pvt_state == 2 {
                        ok &= serial.write_all(&pvt_rate(1)).is_ok();
                        feed.pvt_enabled = true;
                    } else {
                        waiting = true;
                        next_poll = mono() + 0.25;
                    }
                }
                if leap_enabled && !waiting {
                    ok &= serial.write_all(&timels_poll()).is_ok();
                }
                if !ok && verbose > 1 {
                    eprintln!("gpsfeed: request write failed");
                }
            }
            feed.check_silence(mono());
            for m in feed.messages.drain(..) {
                eprintln!("{m}");
            }
            // a client of the query port: permitted polls go to the receiver (and only while its data is valid)
            if let Some(q) = query.as_mut() {
                let ok = !feed.garbled(mono());
                q.service(ok, verbose, &mut |bytes| serial.write_all(bytes));
            }
            // (with a query port the read waits a shorter time, so that a client's poll is not kept waiting)
            match serial.read_byte(Duration::from_millis(if query.is_some() { 20 } else { 250 })) {
                Ok(Some(b)) => {
                    if let Some(q) = query.as_mut() {
                        q.to_client(&[b]);
                    }
                    let d = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
                    let arrival = Arrival { sec: d.as_secs() as i64, usec: d.subsec_micros() as i64 };
                    feed.byte(b, arrival, mono());
                    for m in feed.messages.drain(..) {
                        eprintln!("{m}");
                    }
                }
                Ok(None) => {}
                Err(_) => break, // the port is gone
            }
        }
        if STOP.load(Ordering::SeqCst) {
            // leave the receiver as it was found: NAV-PVT back to its original rate
            if let Some((frame, text)) = pvt_restore(&feed) {
                if serial.write_all(&frame).is_ok() && verbose > 0 {
                    eprintln!("{text}");
                }
            } else if use_ubx && feed.pvt_enabled && verbose > 0 {
                eprintln!("gpsfeed: leaving UBX-NAV-PVT as it is");
            }
            break;
        }
        eprintln!("gpsfeed: lost {port}, reopening");
        pause_s(1.0);
    }
    0
}
