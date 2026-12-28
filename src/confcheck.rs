//! `gpsctl --validate`: checks a gpsctl.conf and says what is wrong with it.  A port of the C gpsctl's confcheck.c, and
//! it says the same things in the same words.
//!
//! The file is checked in four ways:
//! - every section and entry in it must be one that gpsctl or gpsfeed reads (a misspelt one is otherwise ignored without
//!   a word, and the default is used), and is reported with the nearest real name;
//! - every entry that gpsctl reads should be in it (missing entries are only a warning: the default is used).  gpsfeed's
//!   entries are not asked for, as gpsctl does not need them, but they are checked when they are there;
//! - every value is read by the same functions that gpsctl itself reads it with, so "nonsensical" means exactly what it
//!   means in a real run (not a number, out of range, not a yes/no, not a known name, ...);
//! - an entry given twice (only the last one counts), and settings that contradict each other.
//!
//! `TABLE` is the list of everything gpsctl and gpsfeed read from the file.  When a config read is added, changed or
//! removed, change the table to match (types, ranges and defaults are repeated here, as the readers take them as arguments).

use crate::cfg_nav5_cfg;
use crate::config::Config;
use crate::serial::VALID_BAUDS;

#[derive(Clone, Copy, PartialEq)]
enum Ty { Bool, Int, Double, Baud, BaudOrNone, Sync, NmeaVersion, Utc, DynModel, FixMode, Channels, SocketPath, DevicePath, Source, Group }

struct Entry {
    section: &'static str,
    key: &'static str,
    ty: Ty,
    def: f64,
    def_text: &'static str,
    lo: f64,
    hi: f64,
    optional: bool,
}

const fn e(section: &'static str, key: &'static str, ty: Ty, def: f64, def_text: &'static str, lo: f64, hi: f64, optional: bool) -> Entry {
    Entry { section, key, ty, def, def_text, lo, hi, optional }
}
const fn b(section: &'static str, key: &'static str, def: f64, t: &'static str) -> Entry { e(section, key, Ty::Bool, def, t, 0.0, 0.0, false) }
const fn ch(section: &'static str, key: &'static str, def: f64, t: &'static str) -> Entry { e(section, key, Ty::Channels, def, t, 0.0, 255.0, false) }

const I32MAX: f64 = 2147483647.0;

#[rustfmt::skip]
static TABLE: [Entry; 67] = [
    e("gpsctl", "port", Ty::DevicePath, 0.0, "/dev/serial0", 0.0, 0.0, false),
    e("gpsctl", "sync method", Ty::Sync, 3.0, "ubx", 0.0, 0.0, false),
    e("gpsctl", "verbosity", Ty::Int, 1.0, "1", i32::MIN as f64, i32::MAX as f64, false),
    e("gpsctl", "baud rate", Ty::BaudOrNone, 0.0, "leave the receiver alone", 0.0, 0.0, false),
    e("gpsctl", "autobaud minimum", Ty::Baud, 9600.0, "9600", 0.0, 0.0, false),
    e("gpsctl", "autobaud maximum", Ty::Baud, 921600.0, "921600", 0.0, 0.0, false),
    b("gpsctl", "prefer beidou to glonass if both enabled", 0.0, "no"),

    e("gpsfeed", "socket", Ty::SocketPath, 0.0, "/var/run/chrony.clk.ttyAMA0.sock", 0.0, 0.0, false),
    e("gpsfeed", "source", Ty::Source, 0.0, "nmea", 0.0, 0.0, false),
    e("gpsfeed", "leap", Ty::Bool, 1.0, "yes", 0.0, 0.0, false),
    e("gpsfeed", "query port", Ty::SocketPath, 0.0, "none", 0.0, 0.0, true),
    e("gpsfeed", "query group", Ty::Group, 0.0, "the receiver port's group", 0.0, 0.0, true),

    b("NMEA", "enabled", -1.0, "leave it alone"),
    e("NMEA", "version", Ty::NmeaVersion, 65.0, "4.1", 0.0, 0.0, false),
    b("NMEA", "GGA", 0.0, "off"), b("NMEA", "GLL", 0.0, "off"), b("NMEA", "GSA", 0.0, "off"), b("NMEA", "GSV", 0.0, "off"),
    b("NMEA", "RMC", 1.0, "on"), b("NMEA", "VTG", 0.0, "off"), b("NMEA", "GRS", 0.0, "off"), b("NMEA", "GST", 0.0, "off"),
    b("NMEA", "ZDA", 1.0, "on"),

    b("GPS", "enabled", 1.0, "yes"), ch("GPS", "minimum channels", 8.0, "8"), ch("GPS", "maximum channels", 16.0, "16"),
    b("SBAS", "enabled", 0.0, "no"), ch("SBAS", "minimum channels", 1.0, "1"), ch("SBAS", "maximum channels", 3.0, "3"),
    b("Galileo", "enabled", 1.0, "yes"), ch("Galileo", "minimum channels", 4.0, "4"), ch("Galileo", "maximum channels", 8.0, "8"),
    b("Beidou", "enabled", 0.0, "no"), ch("Beidou", "minimum channels", 8.0, "8"), ch("Beidou", "maximum channels", 16.0, "16"),
    b("IMES", "enabled", 0.0, "no"), ch("IMES", "minimum channels", 0.0, "0"), ch("IMES", "maximum channels", 8.0, "8"),
    b("QZSS", "enabled", 0.0, "no"), ch("QZSS", "minimum channels", 0.0, "0"), ch("QZSS", "maximum channels", 3.0, "3"),
    b("GLONASS", "enabled", 1.0, "yes"), ch("GLONASS", "minimum channels", 8.0, "8"), ch("GLONASS", "maximum channels", 14.0, "14"),

    e("Navigation Engine", "Dynamic model", Ty::DynModel, 2.0, "Stationary", 0.0, 0.0, false),
    e("Navigation Engine", "Fix mode", Ty::FixMode, 2.0, "3D only", 0.0, 0.0, false),
    e("Navigation Engine", "Fixed altitude (2D)", Ty::Double, 0.0, "0", -21474836.48, 21474836.47, false),
    e("Navigation Engine", "Fixed altitude variance (2D)", Ty::Double, 0.0, "0", 0.0, 429496.7295, false),
    e("Navigation Engine", "Minimum elevation", Ty::Int, 20.0, "20", -90.0, 90.0, false),
    e("Navigation Engine", "Position DoP mask", Ty::Double, 10.0, "10", 0.0, 6553.5, false),
    e("Navigation Engine", "Time DoP mask", Ty::Double, 10.0, "10", 0.0, 6553.5, false),
    e("Navigation Engine", "Position accuracy mask", Ty::Int, 40.0, "40", 0.0, 65535.0, false),
    e("Navigation Engine", "Time accuracy mask", Ty::Int, 40.0, "40", 0.0, 65535.0, false),
    e("Navigation Engine", "Static hold threshold", Ty::Int, 0.0, "0", 0.0, 255.0, false),
    e("Navigation Engine", "Dynamic GNSS timeout", Ty::Int, 60.0, "60", 0.0, 255.0, false),
    e("Navigation Engine", "Threshold above C/No", Ty::Int, 8.0, "8", 0.0, 255.0, false),
    e("Navigation Engine", "C/No threshold", Ty::Int, 20.0, "20", 0.0, 255.0, false),
    e("Navigation Engine", "Minimum satellite C/No", Ty::Int, 0.0, "the receiver's own", 0.0, 255.0, false),
    e("Navigation Engine", "Static hold max distance", Ty::Int, 0.0, "0", 0.0, 65535.0, false),
    e("Navigation Engine", "UTC standard", Ty::Utc, 3.0, "USNO", 0.0, 0.0, false),

    e("Time Pulse", "Antenna cable delay", Ty::Int, 56.0, "56", -32768.0, 32767.0, false),
    e("Time Pulse", "RF group delay", Ty::Int, 20.0, "20", -32768.0, 32767.0, false),
    e("Time Pulse", "Unlocked pulse period", Ty::Int, 1000000.0, "1000000", 0.0, I32MAX, false),
    e("Time Pulse", "Unlocked pulse length", Ty::Int, 0.0, "0", 0.0, I32MAX, false),
    e("Time Pulse", "Locked pulse period", Ty::Int, 1000000.0, "1000000", 0.0, I32MAX, false),
    e("Time Pulse", "Locked pulse length", Ty::Int, 500000.0, "500000", 0.0, I32MAX, false),
    e("Time Pulse", "User configurable delay", Ty::Int, 0.0, "0", -I32MAX - 1.0, I32MAX, false),
];

#[derive(Clone, Copy, PartialEq)]
enum Level { Fatal, Error, Warning, Note }   // fatal: the program would stop or refuse to start; error: wrong, but it carries on (the message says what it does instead)

struct Finding { level: Level, line: usize, text: String }

struct FileLine { line: usize, section: String, key: String, raw: String, is_section: bool }

struct Checker<'a> {
    cfg: &'a Config,
    for_feed: bool,                     // checking for gpsfeed, which reads only part of the file
    lines: Vec<FileLine>,
    found: Vec<Finding>,
    values: Vec<(bool, bool, f64)>,     // per table entry: present, bad, effective value
    covered: Vec<bool>,                 // an unknown entry looked like this one, so don't also say it is missing
    fatals: usize,
    errors: usize,
    warnings: usize,
}

// Who is asking.  gpsctl and gpsfeed read the same file but different parts of it, and gpsfeed is not run everywhere, so each
// is asked about its own entries: gpsctl is not asked for [gpsfeed] entries (they are checked if they are there), and gpsfeed
// is asked for its own and for the few of gpsctl's that it reads ([gpsctl] port, baud rate, autobaud minimum and maximum),
// and not for the rest.  A misspelt or repeated entry is reported whoever asks, as it is the file's fault.
fn is_feed_entry(t: &Entry) -> bool { t.section == "gpsfeed" }

/// the entries of gpsctl's sections that gpsfeed reads
fn feed_reads_of_gpsctl(t: &Entry) -> bool {
    t.section == "gpsctl" && matches!(t.key, "port" | "baud rate" | "autobaud minimum" | "autobaud maximum")
}

fn full_key(t: &Entry) -> String { format!("{}:{}", t.section, t.key).to_ascii_lowercase() }
fn shown(t: &Entry) -> String { format!("[{}] {}", t.section, t.key) }

fn distance(a: &str, b: &str) -> usize {
    let (a, b): (Vec<char>, Vec<char>) = (a.chars().collect(), b.chars().collect());
    if a.len() > 90 || b.len() > 90 { return 99; }
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for i in 1..=a.len() {
        let mut diag = row[0];
        row[0] = i;
        for j in 1..=b.len() {
            let up = row[j];
            let cost = usize::from(a[i - 1] != b[j - 1]);
            row[j] = (diag + cost).min(row[j] + 1).min(row[j - 1] + 1);
            diag = up;
        }
    }
    row[b.len()]
}

fn near(d: usize, name: &str) -> bool { d <= 2 || d <= name.len() / 4 }

fn known_section(lsection: &str) -> bool { TABLE.iter().any(|t| t.section.eq_ignore_ascii_case(lsection)) }

fn nearest_section(lsection: &str) -> Option<&'static str> {
    let (mut best, mut bestd) = (None, 99);
    for t in TABLE.iter() {
        let d = distance(lsection, &t.section.to_ascii_lowercase());
        if d < bestd && near(d, &t.section.to_ascii_lowercase()) { bestd = d; best = Some(t.section); }
    }
    best
}

/// For a section whose name is nothing like a real one: the one section that has more than half of its entries, if any.
fn section_by_entries(keys: &[&str]) -> Option<&'static str> {
    let (mut best, mut bestn, mut tie, mut previous) = (None, 0, false, "");
    for t in TABLE.iter() {
        if t.section == previous { continue; }       // (the table is grouped by section)
        previous = t.section;
        let n = keys.iter().filter(|k| find_entry(&t.section.to_ascii_lowercase(), k).is_some()).count();
        if n > bestn { (best, bestn, tie) = (Some(t.section), n, false); } else if n == bestn { tie = true; }
    }
    best.filter(|_| !tie && bestn * 2 > keys.len())
}

fn nearest_key(lsection: &str, lkey: &str) -> Option<usize> {
    let (mut best, mut bestd) = (None, 99);
    for (i, t) in TABLE.iter().enumerate() {
        if !t.section.eq_ignore_ascii_case(lsection) { continue; }
        let lk = t.key.to_ascii_lowercase();
        let d = distance(lkey, &lk);
        if d < bestd && near(d, &lk) { bestd = d; best = Some(i); }
    }
    best
}

/// The nearest of some names to what was written (ignoring case and spaces around it), or None if none is near.
fn nearest_name(text: &str, names: &[&'static str]) -> Option<&'static str> {
    let t = text.trim().to_ascii_lowercase();
    let (mut best, mut bestd) = (None, 99);
    for &n in names {
        let l = n.to_ascii_lowercase();
        let d = distance(&t, &l);
        if d < bestd && near(d, &l) { bestd = d; best = Some(n); }
    }
    best
}

// The names that the settings written as a number or a name may be written as (as cfg_nav5_cfg and the config readers have them)
const SYNC_NAMES: [&str; 3] = ["ascii", "nmea", "ubx"];
const DYN_NAMES: [&str; 10] = ["Portable", "Stationary", "Pedestrian", "Automotive", "Sea", "Air1G", "Air2G", "Air4G", "Watch", "Bike"];
const FIX_NAMES: [&str; 3] = ["2D only", "3D only", "Auto 2D/3D"];
const UTC_NAMES: [&str; 4] = ["Auto", "USNO", "GLONASS", "BeiDou"];
const SOURCE_NAMES: [&str; 2] = ["nmea", "ubx"];

fn find_entry(lsection: &str, lkey: &str) -> Option<usize> {
    TABLE.iter().position(|t| t.section.eq_ignore_ascii_case(lsection) && t.key.eq_ignore_ascii_case(lkey))
}

fn lookup(section: &str, key: &str) -> usize {
    find_entry(section, key).unwrap_or_else(|| panic!("{section}:{key} is not in the table"))
}

/// The lines of the file: each section header and each "key = value", with the section it is in.  (The ini reader keeps no
/// line numbers.)
fn scan(text: &str) -> Vec<FileLine> {
    let mut out = Vec::new();
    let mut section = String::new();
    for (i, raw) in text.lines().enumerate() {
        let s = raw.trim();
        if s.is_empty() || s.starts_with(';') || s.starts_with('#') { continue; }
        if let Some(rest) = s.strip_prefix('[') {
            let Some((name, _)) = rest.split_once(']') else { continue };
            let name = name.trim();
            section = name.to_ascii_lowercase();
            out.push(FileLine { line: i + 1, section: section.clone(), key: String::new(), raw: name.to_string(), is_section: true });
        } else {
            let Some((k, _)) = s.split_once('=') else { continue };
            let k = k.trim();
            out.push(FileLine { line: i + 1, section: section.clone(), key: k.to_ascii_lowercase(), raw: k.to_string(), is_section: false });
        }
    }
    out
}

impl<'a> Checker<'a> {
    /// Should a missing entry be mentioned?
    fn asked(&self, t: &Entry) -> bool {
        !t.optional && if self.for_feed { is_feed_entry(t) || feed_reads_of_gpsctl(t) } else { !is_feed_entry(t) }
    }

    /// Is the entry's value worth checking?  (The NMEA entries gpsfeed doesn't read, but it needs RMC, which they decide.)
    fn checked(&self, t: &Entry) -> bool {
        !self.for_feed || is_feed_entry(t) || feed_reads_of_gpsctl(t) || (t.section == "NMEA" && matches!(t.key, "enabled" | "RMC"))
    }

    fn say(&mut self, level: Level, line: usize, place: &str, text: String) {
        match level { Level::Fatal => self.fatals += 1, Level::Error => self.errors += 1, Level::Warning => self.warnings += 1, Level::Note => {} }
        let text = if place.is_empty() { text } else { format!("{place}: {text}") };
        self.found.push(Finding { level, line, text });
    }

    /// The line of an entry (the last one, which is the one that counts), or 0.
    fn line_of(&self, lsection: &str, lkey: &str) -> usize {
        self.lines.iter().rev().find(|l| !l.is_section && l.section == lsection && l.key == lkey).map_or(0, |l| l.line)
    }
    fn line_of_section(&self, lsection: &str) -> usize {
        self.lines.iter().find(|l| l.is_section && l.section == lsection).map_or(0, |l| l.line)
    }
    fn entry_line(&self, i: usize) -> usize {
        self.line_of(&TABLE[i].section.to_ascii_lowercase(), &TABLE[i].key.to_ascii_lowercase())
    }
    fn line_for(&self, section: &str, key: &str) -> usize { self.entry_line(lookup(section, key)) }
    fn raw_name(&self, lsection: &str, lkey: Option<&str>) -> String {
        self.lines.iter().find(|l| match lkey {
            None => l.is_section && l.section == lsection,
            Some(k) => !l.is_section && l.section == lsection && l.key == k,
        }).map_or_else(|| lkey.unwrap_or(lsection).to_string(), |l| l.raw.clone())
    }

    fn v(&self, section: &str, key: &str) -> f64 { self.values[lookup(section, key)].2 }
    fn ok(&self, section: &str, key: &str) -> bool { !self.values[lookup(section, key)].1 }

    /// Reads an entry exactly as the program does; returns its value and the reader's complaint, if any.
    fn read(&self, i: usize) -> (f64, Option<String>) {
        let t = &TABLE[i];
        let key = full_key(t);
        let mut warn: Vec<String> = Vec::new();
        let value = match t.ty {
            Ty::Bool => {
                let text = self.cfg.get(&key).unwrap_or("");
                let (a, b2) = (self.cfg.bool(&key, false, &mut Vec::new()), self.cfg.bool(&key, true, &mut Vec::new()));
                if self.cfg.get(&key).is_some() && a != b2 {
                    warn.push(format!("{key} = \"{text}\" is not a recognised yes/no value (use yes/no, true/false, on/off or 1/0); using the default"));
                    t.def
                } else { f64::from(a as u8) }
            }
            Ty::Int | Ty::Channels => self.cfg.int(&key, t.def as i64, t.lo as i64, t.hi as i64, &mut warn) as f64,
            Ty::Double => self.cfg.double(&key, t.def, t.lo, t.hi, &mut warn),
            Ty::Baud => {
                let b = self.cfg.int(&key, t.def as i64, 1, i32::MAX as i64, &mut warn);
                if warn.is_empty() && !VALID_BAUDS.contains(&(b as u32)) {
                    warn.push(format!("{key} = {b} is not a valid baud rate (4800, 9600, 19200, etc.); using the default ({})", t.def as i64));
                    t.def
                } else { b as f64 }
            }
            Ty::BaudOrNone => {
                let b = self.cfg.int(&key, 0, 0, i32::MAX as i64, &mut warn);
                if warn.is_empty() && b != 0 && !VALID_BAUDS.contains(&(b as u32)) {
                    warn.push(format!("{key} = {b} is not a valid baud rate (4800, 9600, 19200, etc.); ignoring it"));
                    0.0
                } else { b as f64 }
            }
            Ty::Sync => self.cfg.choice(&key, 3, 1, 3, &[("ascii", 1), ("nmea", 2), ("ubx", 3)], 3, &mut warn) as f64,
            Ty::NmeaVersion => f64::from(self.cfg.nmea_version(&key, 0x41, &mut warn)),
            Ty::Utc => f64::from(cfg_nav5_cfg::utc_standard(self.cfg, &key, 3, &mut warn)),
            Ty::DynModel => f64::from(cfg_nav5_cfg::dynamic_model(self.cfg, &key, 2, &mut warn)),
            Ty::FixMode => f64::from(cfg_nav5_cfg::fix_mode(self.cfg, &key, 2, &mut warn)),
            Ty::SocketPath | Ty::DevicePath | Ty::Source | Ty::Group => t.def,
        };
        (value, warn.into_iter().next())
    }

    fn check_value(&mut self, i: usize) {
        let t = &TABLE[i];
        let key = full_key(t);
        let text = self.cfg.get(&key).map(str::to_string);
        self.values[i] = (text.is_some(), false, t.def);
        let Some(text) = text else { return };
        if !self.checked(t) { return; }
        let name = shown(t);
        let line = self.entry_line(i);
        match t.ty {
            Ty::SocketPath | Ty::DevicePath => {
                if text.is_empty() {
                    if !t.optional { self.say(Level::Error, line, &name, "is empty".into()); }
                } else if !text.starts_with('/') {
                    self.say(Level::Error, line, &name, format!("\"{text}\" is not an absolute path; it would be used as written, relative to the directory the program runs in"));
                    self.values[i].1 = true;
                } else if t.ty == Ty::DevicePath && !text.starts_with("/dev/") {
                    self.say(Level::Warning, line, &name, format!("\"{text}\" is not under /dev/, so it is not a serial port"));
                }
            }
            Ty::Source => {
                if !text.eq_ignore_ascii_case("nmea") && !text.eq_ignore_ascii_case("ubx") {
                    match nearest_name(&text, &SOURCE_NAMES) {
                        Some(g) => self.say(Level::Error, line, &name, format!("\"{text}\" is not nmea or ubx; gpsfeed would use nmea; did you mean \"{g}\"?")),
                        None => self.say(Level::Error, line, &name, format!("\"{text}\" is not nmea or ubx; gpsfeed would use nmea")),
                    }
                    self.values[i].1 = true;
                }
            }
            Ty::Group => {
                if !text.is_empty() && !group_exists(&text) {
                    self.say(Level::Warning, line, &name, format!("there is no group called \"{text}\" on this machine"));
                }
            }
            _ => {
                let (value, warn) = self.read(i);
                self.values[i].2 = value;
                if let Some(w) = warn {
                    self.values[i].1 = true;
                    // the readers' message begins with the key and " = "; the report says that part itself...
                    let m = w.strip_prefix(&key).unwrap_or(&w);
                    let m = m.strip_prefix(" = ").unwrap_or(m);
                    // a name that is nearly right?  (only for the settings that take names, and when it is not a number)
                    let guess = if crate::config::strtol0(&text).is_none() {
                        match t.ty {
                            Ty::Sync => nearest_name(&text, &SYNC_NAMES),
                            Ty::DynModel => nearest_name(&text, &DYN_NAMES),
                            Ty::FixMode => nearest_name(&text, &FIX_NAMES),
                            Ty::Utc => nearest_name(&text, &UTC_NAMES),
                            _ => None,
                        }
                    } else { None };
                    match guess {
                        Some(g) => self.say(Level::Error, line, &name, format!("value {}; did you mean \"{g}\"?", m.trim_end())),
                        None => self.say(Level::Error, line, &name, format!("value {}", m.trim_end())),
                    }
                }
            }
        }
    }

    fn check_unknown(&mut self) {
        // sections first, so that a misspelt one is reported once and not once per entry in it...
        let mut seen: Vec<String> = Vec::new();
        for l in self.lines.iter().filter(|l| l.is_section).map(|l| l.section.clone()).collect::<Vec<_>>() {
            if seen.contains(&l) { continue; }
            seen.push(l.clone());
            if l.is_empty() || known_section(&l) { continue; }
            let mut keys: Vec<&str> = self.lines.iter().filter(|x| !x.is_section && x.section == l).map(|x| x.key.as_str()).collect();
            keys.sort_unstable();
            keys.dedup();
            let count = keys.len();
            let what = if count == 1 { "y is" } else { "ies are" };
            let place = format!("[{}]", self.raw_name(&l, None));
            let line = self.line_of_section(&l);
            let by_name = nearest_section(&l);
            let going = if by_name.is_none() { "going by its entries, " } else { "" };
            match by_name.or_else(|| section_by_entries(&keys)) {
                Some(n) => {
                    let already = self.line_of_section(&n.to_ascii_lowercase());
                    let mut text = format!("unknown section, so its {count} entr{what} ignored; {going}did you mean [{n}]?");
                    if already != 0 {
                        text += &format!(" There is already a [{n}] section at line {already}: move any of these that you want into it");
                    }
                    self.say(Level::Error, line, &place, text);
                }
                None => self.say(Level::Error, line, &place, format!("unknown section, so its {count} entr{what} ignored")),
            }
        }
        // then entries in the sections that are known...
        let mut done: Vec<(String, String)> = Vec::new();
        for l in self.lines.iter().filter(|l| !l.is_section).map(|l| (l.section.clone(), l.key.clone())).collect::<Vec<_>>() {
            if done.contains(&l) { continue; }
            done.push(l.clone());
            let (lsection, lkey) = (l.0.as_str(), l.1.as_str());
            if lsection.is_empty() {
                let (line, raw) = (self.line_of("", lkey), self.raw_name("", Some(lkey)));
                self.say(Level::Error, line, &raw, "entry before any [section] is ignored".into());
                continue;
            }
            if !known_section(lsection) || find_entry(lsection, lkey).is_some() { continue; }
            let sname = TABLE.iter().find(|t| t.section.eq_ignore_ascii_case(lsection)).map_or("", |t| t.section);
            let place = format!("[{sname}] {}", self.raw_name(lsection, Some(lkey)));
            let line = self.line_of(lsection, lkey);
            if let Some(best) = nearest_key(lsection, lkey) {
                self.covered[best] = true;
                self.say(Level::Error, line, &place, format!("unknown entry, ignored; did you mean \"{}\"?", TABLE[best].key));
                continue;
            }
            // the right name in the wrong section?
            let others: Vec<String> = TABLE.iter().filter(|t| t.key.eq_ignore_ascii_case(lkey)).take(3).map(|t| format!("[{}]", t.section)).collect();
            if others.is_empty() {
                self.say(Level::Error, line, &place, "unknown entry, ignored".into());
            } else {
                self.say(Level::Error, line, &place, format!("unknown entry, ignored (there is one of that name in {})", others.join(", ")));
            }
        }
    }

    fn check_duplicates(&mut self) {
        for i in 0..self.lines.len() {
            if self.lines[i].is_section { continue; }
            let next = self.lines[i + 1..].iter().find(|l| !l.is_section && l.section == self.lines[i].section && l.key == self.lines[i].key).map(|l| l.line);
            let Some(next) = next else { continue };
            let place = match find_entry(&self.lines[i].section, &self.lines[i].key) {
                Some(t) => shown(&TABLE[t]),
                None => format!("[{}] {}", self.lines[i].section, self.lines[i].raw),
            };
            let line = self.lines[i].line;
            self.say(Level::Warning, line, &place, format!("set again on line {next}; only the last one counts, so this one is ignored"));
        }
    }

    fn check_missing(&mut self) {
        let mut i = 0;
        while i < TABLE.len() {
            let section = TABLE[i].section;
            let mut end = i;
            while end < TABLE.len() && TABLE[end].section == section { end += 1; }
            let group = i..end;
            i = end;
            let missing: Vec<String> = group.filter(|&j| self.asked(&TABLE[j]) && !self.values[j].0 && !self.covered[j])
                .map(|j| format!("{} ({})", TABLE[j].key, TABLE[j].def_text)).collect();
            let n = missing.len();
            if n == 0 { continue; }
            let list = missing.join(", ");
            let sline = self.line_of_section(&section.to_ascii_lowercase());
            let place = format!("[{section}]");
            if sline == 0 {
                self.say(Level::Warning, 0, &place, format!("section is missing; the defaults are used: {list}"));
            } else {
                self.say(Level::Warning, sline, &place, format!("{n} entr{} not set; the default{} used: {list}",
                    if n == 1 { "y is" } else { "ies are" }, if n == 1 { " is" } else { "s are" }));
            }
        }
    }

    fn cross_checks(&mut self) {
        let gpsctl = !self.for_feed;
        for s in ["GPS", "SBAS", "Galileo", "Beidou", "IMES", "QZSS", "GLONASS"] {
            if gpsctl && self.ok(s, "minimum channels") && self.ok(s, "maximum channels") && self.v(s, "minimum channels") > self.v(s, "maximum channels") {
                let (line, mn, mx) = (self.line_for(s, "minimum channels"), self.v(s, "minimum channels") as i64, self.v(s, "maximum channels") as i64);
                self.say(Level::Error, line, &format!("[{s}] minimum channels"), format!("{mn} is above maximum channels ({mx}); the defaults ({:.0} and {:.0}) are used for both",
                    TABLE[lookup(s, "minimum channels")].def, TABLE[lookup(s, "maximum channels")].def));
            }
        }
        let (gps, galileo) = (self.v("GPS", "enabled") != 0.0, self.v("Galileo", "enabled") != 0.0);
        let (beidou, glonass) = (self.v("Beidou", "enabled") != 0.0, self.v("GLONASS", "enabled") != 0.0);
        if gpsctl && self.ok("GPS", "enabled") && self.ok("Galileo", "enabled") && self.ok("Beidou", "enabled") && self.ok("GLONASS", "enabled") {
            if !gps && !galileo && !beidou && !glonass {
                self.say(Level::Error, 0, "satellite systems", "none of GPS, Galileo, BeiDou and GLONASS is enabled, so the receiver could not get a fix".into());
            }
            if beidou && glonass && (gps || galileo) {
                let prefer = self.v("gpsctl", "prefer beidou to glonass if both enabled") != 0.0;
                let line = self.line_for("Beidou", "enabled");
                self.say(Level::Warning, line, "[Beidou] enabled", format!(
                    "BeiDou and GLONASS are both enabled, but they cannot run together with GPS or Galileo; \"prefer beidou to glonass if both enabled\" is {}, so {} is switched off",
                    if prefer { "yes" } else { "no" }, if prefer { "GLONASS" } else { "BeiDou" }));
            }
        }
        for phase in if gpsctl { &["Unlocked", "Locked"][..] } else { &[][..] } {
            let (period, length) = (format!("{phase} pulse period"), format!("{phase} pulse length"));
            if self.ok("Time Pulse", &period) && self.ok("Time Pulse", &length) && self.v("Time Pulse", &period) > 0.0 && self.v("Time Pulse", &length) > self.v("Time Pulse", &period) {
                let line = self.line_for("Time Pulse", &length);
                let (l, p) = (self.v("Time Pulse", &length), self.v("Time Pulse", &period));
                self.say(Level::Error, line, &format!("[Time Pulse] {length}"), format!("{l:.0} is longer than the {period} ({p:.0})"));
            }
        }
        if self.ok("gpsctl", "autobaud minimum") && self.ok("gpsctl", "autobaud maximum") && self.v("gpsctl", "autobaud minimum") > self.v("gpsctl", "autobaud maximum") {
            let line = self.line_for("gpsctl", "autobaud minimum");
            let (mn, mx) = (self.v("gpsctl", "autobaud minimum"), self.v("gpsctl", "autobaud maximum"));
            self.say(Level::Fatal, line, "[gpsctl] autobaud minimum", format!("{mn:.0} is above autobaud maximum ({mx:.0}); with -a, gpsctl and gpsfeed refuse to run"));
        }
        for k in ["C/No threshold", "Minimum satellite C/No"] {
            if gpsctl && self.ok("Navigation Engine", k) && self.v("Navigation Engine", k) > 60.0 {
                let (line, v) = (self.line_for("Navigation Engine", k), self.v("Navigation Engine", k));
                self.say(Level::Warning, line, &format!("[Navigation Engine] {k}"), format!("{v:.0} dBHz is higher than any receiver reports, so no satellite would pass"));
            }
        }
        for k in ["Position DoP mask", "Time DoP mask"] {
            let i = lookup("Navigation Engine", k);
            if gpsctl && self.ok("Navigation Engine", k) && self.values[i].0 && self.v("Navigation Engine", k) < 1.0 {
                let (line, v) = (self.entry_line(i), self.v("Navigation Engine", k));
                self.say(Level::Warning, line, &format!("[Navigation Engine] {k}"), format!("{v} is below 1, and DoP is never below 1, so no fix would pass"));
            }
        }
        if gpsctl && self.ok("Navigation Engine", "Minimum elevation") && self.v("Navigation Engine", "Minimum elevation") > 60.0 {
            let (line, v) = (self.line_for("Navigation Engine", "Minimum elevation"), self.v("Navigation Engine", "Minimum elevation"));
            self.say(Level::Warning, line, "[Navigation Engine] Minimum elevation", format!("{v:.0} degrees leaves very few satellites to use"));
        }

        // NMEA, and what gpsfeed needs of it...
        let nmea_enabled = self.v("NMEA", "enabled");
        let any_msg = ["GGA", "GLL", "GSA", "GSV", "RMC", "VTG", "GRS", "GST", "ZDA"].iter().any(|m| self.v("NMEA", m) != 0.0);
        let source = self.cfg.get("gpsfeed:source").map(str::to_string);
        let feed_nmea = source.as_deref().map_or(true, |s| !s.eq_ignore_ascii_case("ubx"));
        if feed_nmea {
            let why = if source.is_some() { "" } else { ", the default" };
            if nmea_enabled == 0.0 {
                let l = self.line_for("gpsfeed", "source");
                let line = if l != 0 { l } else { self.line_for("NMEA", "enabled") };
                self.say(Level::Error, line, "[gpsfeed] source", format!("gpsfeed takes the time from NMEA (source = nmea{why}), but [NMEA] enabled turns NMEA off; use source = ubx or turn NMEA on"));
            } else if self.v("NMEA", "RMC") == 0.0 {
                let line = self.line_for("NMEA", "RMC");
                self.say(Level::Error, line, "[NMEA] RMC", format!("off, but gpsfeed takes the time from NMEA (source = nmea{why}) and needs RMC; turn RMC on or use source = ubx"));
            }
        }
        if gpsctl && nmea_enabled != 0.0 && !any_msg {
            let line = self.line_for("NMEA", "enabled");
            self.say(Level::Warning, line, "[NMEA]", "NMEA is enabled but every message is off, so the receiver sends none".into());
        }
        if gpsctl && self.ok("NMEA", "version") && self.v("NMEA", "version") < 65.0 && (galileo || beidou) {
            let line = self.line_for("NMEA", "version");
            self.say(Level::Note, line, "[NMEA] version", "Galileo and BeiDou need NMEA 4.1 or later, so gpsctl raises it to 4.1".into());
        }

        // gpsfeed's files must be different files...
        let port = self.cfg.get("gpsctl:port").map(str::to_string);
        let sock = self.cfg.get("gpsfeed:socket").map(str::to_string);
        if let Some(q) = self.cfg.get("gpsfeed:query port").map(str::to_string).filter(|q| !q.is_empty()) {
            let line = self.line_for("gpsfeed", "query port");
            if sock.as_deref() == Some(q.as_str()) {
                self.say(Level::Error, line, "[gpsfeed] query port", format!("is the same file as socket ({q})"));
            }
            if port.as_deref() == Some(q.as_str()) {
                self.say(Level::Error, line, "[gpsfeed] query port", format!("is the same file as the receiver's port ({q})"));
            }
        }
    }
}

/// Is there a group of this name?  (/etc/group; the C tool asks the system, which also knows groups from other sources.)
fn group_exists(name: &str) -> bool {
    match std::fs::read_to_string("/etc/group") {
        Ok(text) => text.lines().any(|l| l.split(':').next() == Some(name)),
        Err(_) => true,
    }
}

/// Checks the configuration `text` (read from `path`, which is only named in the report).  Returns the report and the exit
/// status: 0 if there is nothing wrong enough to stop at (warnings don't count), 1 if there are errors.
pub fn validate(path: &str, text: &str, as_gpsfeed: bool) -> (String, i32) {
    // a file with a line that isn't understood isn't read at all, so there is nothing else to check
    if !crate::config::is_readable_ini(text) {
        let mut out = format!("Checking {path}{}\n", if as_gpsfeed { " as gpsfeed reads it" } else { "" });
        let bad = crate::config::bad_lines(text);
        for (n, _) in &bad {
            out.push_str(&format!("  fatal:   line {n}: not a \"name = value\" or \"[section]\" line (a comment can't follow a section); gpsctl and gpsfeed refuse to start with a file like that\n"));
        }
        if bad.is_empty() {
            out.push_str("  fatal:   it cannot be read as a configuration file (a line too long?); gpsctl and gpsfeed refuse to start with a file like that\n");
        } else {
            out.push_str(&format!("  Nothing else is checked until {} put right.\n", if bad.len() == 1 { "that line is" } else { "those lines are" }));
        }
        return (out, 1);
    }
    let cfg = Config::parse_ini(text);
    let mut c = Checker {
        cfg: &cfg, for_feed: as_gpsfeed, lines: scan(text), found: Vec::new(), values: vec![(false, false, 0.0); TABLE.len()],
        covered: vec![false; TABLE.len()], fatals: 0, errors: 0, warnings: 0,
    };
    for i in 0..TABLE.len() { c.check_value(i); }
    c.check_unknown();
    c.check_duplicates();
    c.check_missing();
    c.cross_checks();

    let mut out = format!("Checking {path}{}\n", if as_gpsfeed { " as gpsfeed reads it" } else { "" });
    c.found.sort_by_key(|f| if f.line == 0 { usize::MAX } else { f.line });   // (stable: findings about no one line come last)
    for f in &c.found {
        let place = if f.line > 0 { format!("line {}: ", f.line) } else { String::new() };
        let tag = match f.level { Level::Fatal => "fatal:", Level::Error => "error:", Level::Warning => "warning:", Level::Note => "note:" };
        out.push_str(&format!("  {tag:<8} {place}{}\n", f.text));
    }
    if c.fatals == 0 && c.errors == 0 && c.warnings == 0 {
        out.push_str("  No problems found.\n");
    } else {
        let fatal = if c.fatals > 0 { format!("{} fatal, ", c.fatals) } else { String::new() };
        out.push_str(&format!("  {fatal}{} error{}, {} warning{}\n", c.errors, if c.errors == 1 { "" } else { "s" }, c.warnings, if c.warnings == 1 { "" } else { "s" }));
    }
    (out, i32::from(c.fatals > 0 || c.errors > 0))
}

/// Reads the file and checks it.
pub fn validate_file(path: &str, as_gpsfeed: bool) -> (String, i32) {
    let head = format!("Checking {path}{}\n", if as_gpsfeed { " as gpsfeed reads it" } else { "" });
    let why = match std::fs::metadata(path) {
        Err(_) => "there is no such file",
        Ok(m) if m.is_dir() => return (format!("{head}  error:   this is a directory, not a configuration file\n"), 1),
        Ok(_) => match std::fs::read(path) {
            Ok(bytes) => return validate(path, &String::from_utf8_lossy(&bytes), as_gpsfeed),
            Err(_) => "it cannot be read (no permission?)",
        },
    };
    // a file that isn't there, or can't be opened: gpsctl goes on with its defaults, but gpsfeed will not start
    let body = if as_gpsfeed { format!("  fatal:   {why}; gpsfeed refuses to start without it\n") }
               else { format!("  error:   {why}; gpsctl would run on its built-in defaults (gpsfeed refuses to start without it)\n") };
    (format!("{head}{body}"), 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SHIPPED: &str = include_str!("../etc/gpsctl.conf");

    fn check(text: &str) -> (String, i32) { validate("test.conf", text, false) }

    #[test]
    fn the_shipped_file_is_clean() {
        assert_eq!(check(SHIPPED), ("Checking test.conf\n  No problems found.\n".to_string(), 0));
    }

    #[test]
    fn every_entry_in_the_table_is_in_the_shipped_file_or_optional() {
        let lines = scan(SHIPPED);
        for t in TABLE.iter().filter(|t| !t.optional) {
            assert!(lines.iter().any(|l| !l.is_section && l.section.eq_ignore_ascii_case(t.section) && l.key.eq_ignore_ascii_case(t.key)),
                    "{} is not in the shipped file", shown(t));
        }
    }

    #[test]
    fn a_misspelt_section_is_named_with_the_right_one() {
        let (report, status) = check(&SHIPPED.replace("[Galileo]", "[Galilei]"));
        assert!(report.contains("[Galilei]: unknown section, so its 3 entries are ignored; did you mean [Galileo]?"), "{report}");
        assert_eq!(status, 1);
        assert!(report.contains("[Galileo]: section is missing"), "{report}");
    }

    #[test]
    fn a_section_with_an_unlike_name_is_guessed_from_its_entries() {
        let (report, _) = check("[gps control]\nport = /dev/ttyAMA0\nsync method = ubx\n");
        assert!(report.contains("going by its entries, did you mean [gpsctl]?"), "{report}");
        // "enabled" is in several sections, so there is nothing to choose between them
        let (report, _) = check("[zzzzzzzzzzzz]\nenabled = yes\n");
        assert!(!report.contains("did you mean"), "{report}");
    }

    #[test]
    fn a_misspelt_entry_is_named_and_not_also_missing() {
        let (report, status) = check(&SHIPPED.replace("Minimum elevation", "Minimun elevation"));
        assert!(report.contains("unknown entry, ignored; did you mean \"Minimum elevation\"?"), "{report}");
        assert!(!report.contains("not set"), "{report}");
        assert_eq!(status, 1);
    }

    #[test]
    fn duplicates_are_flagged_at_the_ignored_line() {
        let (report, status) = check("[gpsctl]\nverbosity = 1\nverbosity = 2\n");
        assert!(report.contains("line 2: [gpsctl] verbosity: set again on line 3; only the last one counts, so this one is ignored"), "{report}");
        assert_eq!(status, 0, "a duplicate is a warning: {report}");
    }

    #[test]
    fn bad_values_are_errors_and_say_what_is_wrong() {
        let (report, status) = check("[Time Pulse]\nAntenna cable delay = 56 nanoseconds\n[GPS]\nminimum channels = 20\nmaximum channels = 16\n");
        assert!(report.contains("line 2: [Time Pulse] Antenna cable delay: value \"56 nanoseconds\" is not a whole number; using the default (56)"), "{report}");
        assert!(report.contains("line 4: [GPS] minimum channels: 20 is above maximum channels (16); the defaults (8 and 16) are used for both"), "{report}");
        assert_eq!(status, 1);
    }

    #[test]
    fn a_misspelt_name_value_suggests_the_nearest() {
        let (report, _) = check(&SHIPPED.replace("sync method = ubx", "sync method = ubbx").replace("Stationary", "Statonary"));
        assert!(report.contains("sync method: value \"ubbx\" is not a number or a recognised name (use ascii, nmea, ubx); using the default (ubx); did you mean \"ubx\"?"), "{report}");
        assert!(report.contains("did you mean \"Stationary\"?"), "{report}");
        let (report, _) = check(&SHIPPED.replace("sync method = ubx", "sync method = zzzzzz"));
        assert!(!report.contains("did you mean"), "{report}");
    }

    #[test]
    fn what_would_stop_the_program_is_fatal() {
        let (report, status) = check("[gpsctl]\nautobaud minimum = 921600\nautobaud maximum = 9600\n");
        assert!(report.contains("fatal:   line 2: [gpsctl] autobaud minimum: 921600 is above autobaud maximum (9600); with -a, gpsctl and gpsfeed refuse to run"), "{report}");
        assert!(report.contains("1 fatal, 0 errors,"), "{report}");
        assert_eq!(status, 1);
        let (report, status) = validate_file("/nonexistent/gpsctl.conf", false);
        assert!(report.contains("error:   there is no such file; gpsctl would run on its built-in defaults"), "{report}");
        assert_eq!(status, 1);
        let (report, _) = validate_file("/nonexistent/gpsctl.conf", true);
        assert!(report.contains("fatal:   there is no such file; gpsfeed refuses to start without it"), "{report}");
        let (report, _) = validate_file("/tmp", false);
        assert!(report.contains("error:   this is a directory"), "{report}");
    }

    #[test]
    fn a_line_that_is_neither_a_section_nor_an_entry_is_reported() {
        let (report, status) = check("[gpsctl]\nthis line is garbage\n[GPS\n");
        assert!(report.contains("fatal:   line 2: not a \"name = value\" or \"[section]\" line"), "{report}");
        assert!(report.contains("line 3: not a"), "{report}");
        assert_eq!(status, 1);
    }

    #[test]
    fn missing_entries_are_a_warning_but_gpsfeed_is_not_asked_for() {
        let (report, status) = check("[gpsctl]\nport = /dev/ttyAMA0\n");
        assert!(report.contains("[gpsctl]: 6 entries are not set"), "{report}");
        assert!(report.contains("[GPS]: section is missing"), "{report}");
        assert!(!report.contains("[gpsfeed]"), "{report}");
        assert_eq!(status, 0);
    }

    #[test]
    fn contradictions_are_found() {
        let nmea_on = SHIPPED.replace("enabled = false", "enabled = true");
        let text = nmea_on.replace("source = ubx", "source = nmea").replace("RMC = on", "RMC = off");
        let (report, status) = check(&text);
        assert!(report.contains("needs RMC"), "{report}");
        assert_eq!(status, 1);
        let (report, _) = check(&SHIPPED.replace("Locked pulse length = 125000", "Locked pulse length = 2000000"));
        assert!(report.contains("2000000 is longer than the Locked pulse period (250000)"), "{report}");
    }

    #[test]
    fn gpsfeed_is_asked_for_its_own_entries_and_the_few_of_gpsctls_that_it_reads() {
        let (report, status) = validate("test.conf", "[gpsctl]\nport = /dev/ttyAMA0\n[GPS]\nminimum channels = 20\nmaximum channels = 16\n", true);
        assert!(report.starts_with("Checking test.conf as gpsfeed reads it\n"), "{report}");
        assert!(report.contains("[gpsctl]: 3 entries are not set"), "{report}");      // baud rate, autobaud minimum, maximum
        assert!(report.contains("[gpsfeed]: section is missing"), "{report}");
        assert!(!report.contains("[GPS]"), "{report}");                               // not gpsfeed's business
        assert_eq!(status, 0);
        let (report, status) = validate("test.conf", &SHIPPED.replace("[Galileo]", "[Galilei]"), true);
        assert!(report.contains("did you mean [Galileo]?"), "{report}");               // a typo is the file's fault
        assert_eq!(status, 1);
    }

    #[test]
    fn findings_are_in_line_order() {
        let (report, _) = check("[GPS]\nminimum channels = 20\nmaximum channels = 16\n[gpsctl]\nverbosity = x\n");
        let at = |s: &str| report.find(s).unwrap_or_else(|| panic!("{s} in {report}"));
        assert!(at("line 2:") < at("line 5:"), "{report}");
    }
}
