//! gpsctl.conf settings, read the way gpsctl's getConfigBool()/getConfigInt()/iniparser_getdouble() read them.
//! Keys are lower-case "section:key" (as iniparser names them).  The ini parser is deliberately simple: `[section]`,
//! `key = value`, full-line `;`/`#` comments and trailing ` ;`/` #` comments, optional "double quotes" around a value.

use std::collections::HashMap;

/// The file's lines as iniparser sees them: a trailing `\` joins a line to the next.  Each comes with the number of its
/// last physical line.  The second value is the number of a line too long for iniparser, which reads no further.
fn logical_lines(text: &str) -> (Vec<(usize, String)>, Option<usize>) {
    let mut lines = Vec::new();
    let mut held = String::new();
    for (n, raw) in text.split_inclusive('\n').enumerate() {
        if held.len() + raw.len() > 1023 && !(raw.len() + held.len() == 1024 && !raw.ends_with('\n')) {
            return (lines, Some(n + 1));
        }
        held.push_str(raw.trim_end());
        if held.ends_with('\\') {
            held.pop();
            continue;
        }
        lines.push((n + 1, std::mem::take(&mut held)));
    }
    (lines, None)
}

/// iniparser's rule: empty, a comment, `[section]` with nothing after it, or `name = value`.
fn understood(line: &str) -> bool {
    let w = line.trim();
    w.is_empty() || w.starts_with(';') || w.starts_with('#') || (w.starts_with('[') && w.ends_with(']')) || w.find('=').is_some_and(|i| i > 0)
}

/// The lines that stop gpsctl and gpsfeed from reading the file at all.
pub fn bad_lines(text: &str) -> Vec<(usize, String)> {
    logical_lines(text).0.into_iter().filter(|(_, l)| !understood(l)).collect()
}

/// Whether the file can be read as a configuration file at all.
pub fn is_readable_ini(text: &str) -> bool {
    logical_lines(text).1.is_none() && bad_lines(text).is_empty()
}

/// Says on stderr, in iniparser's words, what is wrong with a file that can't be read.  False if something is.
pub fn report_syntax_errors(path: &str, text: &str) -> bool {
    for (n, line) in bad_lines(text) {
        eprintln!("iniparser: syntax error in {path} ({n}):\n-> {line}");
    }
    if let Some(n) = logical_lines(text).1 {
        eprintln!("iniparser: input line too long in {path} ({n})");
    }
    is_readable_ini(text)
}

#[derive(Debug, Default, Clone)]
pub struct Config {
    map: HashMap<String, String>,
}

impl Config {
    pub fn new() -> Config { Config::default() }

    pub fn set(&mut self, key: &str, value: &str) {
        self.map.insert(key.to_ascii_lowercase(), value.to_string());
    }

    pub fn parse_ini(text: &str) -> Config {
        let mut c = Config::new();
        let mut section = String::new();
        for (_, joined) in logical_lines(text).0 {
            let line = joined.trim();
            if line.is_empty() || line.starts_with(';') || line.starts_with('#') { continue; }
            if let Some(name) = line.strip_prefix('[').and_then(|r| r.strip_suffix(']')) {
                section = name.trim().to_ascii_lowercase();
                continue;
            }
            let Some((k, v)) = line.split_once('=') else { continue };
            let mut v = v.trim();
            if let Some(q) = v.strip_prefix('"') {
                v = q.split('"').next().unwrap_or("");
            } else {
                // as iniparser: an unquoted value ends at the first ';' or '#' (no space needed before it)
                if let Some(i) = v.find([';', '#']) { v = v[..i].trim_end(); }
            }
            c.set(&format!("{section}:{}", k.trim()), v);
        }
        c
    }

    pub fn get(&self, key: &str) -> Option<&str> {
        self.map.get(key).map(String::as_str)
    }

    /// getConfigBool(): iniparser's first-character rule; unrecognised text gives `default` (and a warning).
    pub fn bool(&self, key: &str, default: bool, warn: &mut Vec<String>) -> bool {
        let r = crate::cfg_gnss::ini_bool(self.get(key), default);
        if let Some(v) = self.get(key) {
            if crate::cfg_gnss::ini_bool(Some(v), false) != crate::cfg_gnss::ini_bool(Some(v), true) {
                warn.push(format!("{key} = \"{v}\" is not a recognised yes/no value; using the default"));
            }
        }
        r
    }

    /// getConfigInt(): the whole text must be a number (strtol base 0: decimal, 0x hex, leading-0 octal) inside
    /// min..=max, otherwise the default is used (with a warning).  A number outside the i64 range is reported with
    /// the text from the configuration, as C's ERANGE check does.
    pub fn int(&self, key: &str, default: i64, min: i64, max: i64, warn: &mut Vec<String>) -> i64 {
        let Some(text) = self.get(key) else { return default };
        match strtol0(text) {
            None => { warn.push(format!("{key} = \"{text}\" is not a whole number; using the default ({default})")); default }
            Some((_, true)) => {
                warn.push(format!("{key} = \"{text}\" is outside the range of a long; using the default ({default})"));
                default
            }
            Some((v, false)) if v < min || v > max => {
                warn.push(format!("{key} = {v} is outside {min}..{max}; using the default ({default})"));
                default
            }
            Some((v, false)) => v,
        }
    }

    /// getConfigBaud(): a whole number that is one of the standard rates, otherwise the default (with a warning).
    pub fn baud(&self, key: &str, default: u32, warn: &mut Vec<String>) -> u32 {
        let b = self.int(key, default as i64, 1, i32::MAX as i64, warn);
        if crate::serial::VALID_BAUDS.contains(&(b as u32)) { b as u32 } else {
            warn.push(format!("{key} = {b} is not a valid baud rate (4800, 9600, 19200, etc.); using the default ({default})"));
            default
        }
    }

    /// getConfigBaudOrNone(): 0 (or no entry) means no preference, anything else must be a standard rate; a bad value is
    /// warned about and ignored (0).
    pub fn baud_or_none(&self, key: &str, warn: &mut Vec<String>) -> u32 {
        let b = self.int(key, 0, 0, i32::MAX as i64, warn);
        if b != 0 && !crate::serial::VALID_BAUDS.contains(&(b as u32)) {
            warn.push(format!("{key} = {b} is not a valid baud rate (4800, 9600, 19200, etc.); ignoring it"));
            0
        } else { b as u32 }
    }

    /// getConfigChoice(): a setting written as a number or as one of a few names ("Stationary" for dynamic model 2).  A
    /// name is matched whole, ignoring case and spaces around it; `names` lists them, and the first `canonical` are the
    /// ones the warning mentions (the rest are other spellings that are accepted, the ones -Q config prints).  Text that
    /// is neither a name nor a number gives the default (with a warning); a number goes through `int()`.
    pub fn choice(&self, key: &str, default: i64, min: i64, max: i64, names: &[(&str, i64)], canonical: usize, warn: &mut Vec<String>) -> i64 {
        let Some(text) = self.get(key) else { return default };
        let t = text.trim_matches(|c: char| c.is_ascii_whitespace());
        if let Some(&(_, v)) = names.iter().find(|(n, _)| n.eq_ignore_ascii_case(t)) { return v; }
        if strtol0(text).is_none() {
            let list = names[..canonical].iter().map(|(n, _)| *n).collect::<Vec<_>>().join(", ");
            let def_name = names[..canonical].iter().find(|(_, v)| *v == default).map(|(n, _)| n.to_string()).unwrap_or_else(|| default.to_string());
            warn.push(format!("{key} = \"{text}\" is not a number or a recognised name (use {list}); using the default ({def_name})"));
            return default;
        }
        self.int(key, default, min, max, warn)
    }

    /// getConfigDouble(): the whole text must be a finite number inside min..=max, otherwise the default is used (with
    /// a warning).
    pub fn double(&self, key: &str, default: f64, min: f64, max: f64, warn: &mut Vec<String>) -> f64 {
        let Some(text) = self.get(key) else { return default };
        match strtod_whole(text) {
            None => { warn.push(format!("{key} = \"{text}\" is not a number; using the default ({default})")); default }
            Some(v) if v < min || v > max => {
                warn.push(format!("{key} = {v} is outside {min}..{max}; using the default ({default})"));
                default
            }
            Some(v) => v,
        }
    }

    /// getConfigNMEAVersion(): the NMEA version byte for the receiver.  The text must be a number that names a version
    /// u-blox defines (see `cfg_nmea::version_from_number`), otherwise the default byte is used (with a warning).
    pub fn nmea_version(&self, key: &str, default: u8, warn: &mut Vec<String>) -> u8 {
        let Some(text) = self.get(key) else { return default };
        let Some(value) = strtod_whole(text) else {
            warn.push(format!("{key} = \"{text}\" is not a number; using the default (0x{default:02X})"));
            return default;
        };
        match crate::cfg_nmea::version_from_number(value) {
            Some(v) => v,
            None => {
                warn.push(format!("{key} = {text} is not 2.1, 2.3, 4.0, 4.1 or 4.11; using the default (0x{default:02X})"));
                default
            }
        }
    }
}

/// strtol(text, &end, 0) that succeeds only if it consumed the whole (non-empty) text.  The value saturates to the
/// i64 range, as strtol does; `true` in the second element says that it did (strtol's ERANGE).
pub fn strtol0(text: &str) -> Option<(i64, bool)> {
    let b = text.as_bytes();
    let mut i = 0;
    while i < b.len() && matches!(b[i], b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c) { i += 1; }
    let mut neg = false;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') { neg = b[i] == b'-'; i += 1; }
    let mut radix = 10u32;
    if i + 2 < b.len() + 0 && b[i] == b'0' && (b[i + 1] | 0x20) == b'x' && (b[i + 2] as char).is_ascii_hexdigit() {
        radix = 16;
        i += 2;
    } else if i < b.len() && b[i] == b'0' {
        radix = 8;
    }
    let start = i;
    let limit = if neg { i64::MAX as i128 + 1 } else { i64::MAX as i128 };
    let mut v: i128 = 0;
    let mut overflow = false;
    while i < b.len() {
        match (b[i] as char).to_digit(radix) {
            Some(d) => {
                if !overflow {
                    v = v * radix as i128 + d as i128;
                    if v > limit { overflow = true; }
                }
                i += 1;
            }
            None => break,
        }
    }
    if i == start || i != b.len() { return None; }
    let value = if overflow {
        if neg { i64::MIN } else { i64::MAX }
    } else if neg {
        (-v) as i64
    } else {
        v as i64
    };
    Some((value, overflow))
}

/// strtod() that succeeds only if it consumed the whole text and the result is finite.  (Decimal forms only; C also
/// accepts hex floats, which a config file has no use for.)
pub fn strtod_whole(text: &str) -> Option<f64> {
    let t = text.trim_start();
    let body = t.strip_prefix(['+', '-']).unwrap_or(t);
    if !body.starts_with(|c: char| c.is_ascii_digit() || c == '.') { return None; }
    t.parse::<f64>().ok().filter(|v| v.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strtol_like_c() {
        assert_eq!(strtol0("56"), Some((56, false)));
        assert_eq!(strtol0("-32768"), Some((-32768, false)));
        assert_eq!(strtol0("0x1F"), Some((31, false)));
        assert_eq!(strtol0("010"), Some((8, false)));
        assert_eq!(strtol0("0"), Some((0, false)));
        assert_eq!(strtol0("12abc"), None);
        assert_eq!(strtol0(""), None);
        assert_eq!(strtol0("abc"), None);
        assert_eq!(strtol0("4294967306"), Some((4294967306, false)));
        assert_eq!(strtol0("9223372036854775807"), Some((i64::MAX, false)));
        assert_eq!(strtol0("9223372036854775808"), Some((i64::MAX, true)));
        assert_eq!(strtol0("-9223372036854775808"), Some((i64::MIN, false)));
        assert_eq!(strtol0("-9223372036854775809"), Some((i64::MIN, true)));
    }

    #[test]
    fn overflowing_integer_reports_the_original_text() {
        let c = Config::parse_ini("[t]\nbig = 999999999999999999999\nsmall = -999999999999999999999\n");
        let mut w = vec![];
        assert_eq!(c.int("t:big", 7, i32::MIN as i64, i32::MAX as i64, &mut w), 7);
        assert_eq!(c.int("t:small", 7, i32::MIN as i64, i32::MAX as i64, &mut w), 7);
        assert_eq!(w, vec![
            "t:big = \"999999999999999999999\" is outside the range of a long; using the default (7)".to_string(),
            "t:small = \"-999999999999999999999\" is outside the range of a long; using the default (7)".to_string(),
        ]);
    }

    #[test]
    fn strict_decimals() {
        assert_eq!(strtod_whole("1.15"), Some(1.15));
        assert_eq!(strtod_whole("-.5"), Some(-0.5));
        assert_eq!(strtod_whole("1e2"), Some(100.0));
        for bad in ["abc", "2.5m", "2.5 m", "", "nan", "inf", "1e999", "."] {
            assert_eq!(strtod_whole(bad), None, "{bad}");
        }
    }

    #[test]
    fn getters_follow_gpsctl_with_comments() {
        let c = Config::parse_ini("[t]\ncomment = 56 ; nanoseconds\nhash = 20 # degrees\nunits = 56 nanoseconds\nhex = 0x1F\nrange = 100001\ndcomment = 2.5 ; metres\ndunits = 2.5 m\n");
        let mut w = vec![];
        assert_eq!(c.int("t:comment", -1, -100, 100000, &mut w), 56);
        assert_eq!(c.int("t:hash", -1, -100, 100000, &mut w), 20);
        assert_eq!(c.int("t:hex", -1, -100, 100000, &mut w), 31);
        assert!(w.is_empty());
        assert_eq!(c.int("t:units", -1, -100, 100000, &mut w), -1);
        assert_eq!(c.int("t:range", -1, -100, 100000, &mut w), -1);
        assert_eq!(c.int("t:missing", -1, -100, 100000, &mut w), -1);
        assert_eq!(c.double("t:dcomment", -1.0, -100.0, 100.0, &mut w), 2.5);
        assert_eq!(c.double("t:dunits", -1.0, -100.0, 100.0, &mut w), -1.0);
        assert_eq!(w.len(), 3);
    }

    #[test]
    fn ini_parsing() {
        let c = Config::parse_ini("; c\n[Time Pulse]\nAntenna Cable Delay = 60 ; ns\nx=\"a b\"\ny = 7#c\n");
        assert_eq!(c.get("time pulse:antenna cable delay"), Some("60"));
        assert_eq!(c.get("time pulse:x"), Some("a b"));
        assert_eq!(c.get("time pulse:y"), Some("7"));
    }

    #[test]
    fn shipped_config_reads_cleanly_through_the_tp5_and_nav5_setters() {
        let c = Config::parse_ini(include_str!("../c-golden/gpsctl.conf.shipped"));
        let (mut w, polled36) = (vec![], vec![0u8; 36]);
        crate::cfg_tp5::apply(&[0u8; 32], &c, &mut w).unwrap();
        crate::cfg_nav5_cfg::apply(&polled36, &c, &mut w).unwrap();
        assert!(w.is_empty(), "{w:?}");
        assert_eq!(c.int("time pulse:antenna cable delay", 0, -32768, 32767, &mut w), 56);
    }
}
