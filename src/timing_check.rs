//! The timing health check (`--check_timing`, ubxCheckTiming() in gpsctl): the receiver's settings against the timing
//! settings in gpsctl.conf (read exactly as `configure_for_timing` reads them), and the receiver's live state.
//! A check that fails is a result, not an error.

use crate::cfg_nav5_cfg::{dynamic_model, fix_mode, utc_standard};
use crate::config::Config;
use crate::mon_hw::{self, Hardware};
use crate::nav_pvt::Fix;
use crate::queries::{self, Chain, ReceiverConfig, TimePulse};
use crate::scale_round;
use crate::serial::Transport;
use crate::ubx_io::Ubx;

/// A receiver that has locked reports a few tens of nanoseconds at most.
pub const MAX_TIME_ACCURACY_NS: u32 = 1000;
/// How many differences within one group of settings are described; the rest are only counted.
const MISMATCHES_SHOWN: usize = 3;

/// The NMEA messages `configure_for_timing` sets: name, configuration key, default (GGA, GLL, GSA, GSV, RMC, VTG, GRS, GST, ZDA).
pub const NMEA_MSGS: [(&str, &str, bool); 9] = [
    ("GGA", "nmea:gga", false), ("GLL", "nmea:gll", false), ("GSA", "nmea:gsa", false),
    ("GSV", "nmea:gsv", false), ("RMC", "nmea:rmc", true), ("VTG", "nmea:vtg", false),
    ("GRS", "nmea:grs", false), ("GST", "nmea:gst", false), ("ZDA", "nmea:zda", true),
];

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Status { Pass, Fail, Skip }

impl Status {
    pub fn label(self) -> &'static str {
        match self { Status::Pass => "PASS", Status::Fail => "FAIL", Status::Skip => "SKIP" }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    pub name: &'static str,
    pub status: Status,
    pub detail: String,
}

/// The differences found in one group of settings.
#[derive(Default)]
struct Mismatches { shown: Vec<String>, count: usize }

impl Mismatches {
    fn add(&mut self, text: String) {
        if self.count < MISMATCHES_SHOWN { self.shown.push(text); }
        self.count += 1;
    }
    fn num(&mut self, label: &str, unit: &str, got: i64, expected: i64) {
        if got != expected { self.add(format!("{label} is {got}{unit}, the configuration says {expected}{unit}")); }
    }
    fn flag(&mut self, label: &str, got: bool, expected: bool) {
        let yn = |b: bool| if b { "yes" } else { "no" };
        if got != expected { self.add(format!("{label} is {}, expected {}", yn(got), yn(expected))); }
    }
    fn into_check(self, name: &'static str, ok_text: String) -> Check {
        if self.count == 0 {
            Check { name, status: Status::Pass, detail: ok_text }
        } else if self.count > MISMATCHES_SHOWN {
            Check { name, status: Status::Fail, detail: format!("{}; and {} more differ", self.shown.join("; "), self.count - MISMATCHES_SHOWN) }
        } else {
            Check { name, status: Status::Fail, detail: self.shown.join("; ") }
        }
    }
}

fn check(name: &'static str, status: Status, detail: impl Into<String>) -> Check {
    Check { name, status, detail: detail.into() }
}

/// The checks of the receiver's settings, hardware and live state.  `hw` is what ubxGetHardware() gave (`None` if the
/// receiver did not answer); `fix` is what ubxGetFix() gave: the fix and the time pulse information, or the message of
/// the error.
pub fn evaluate(rc: &ReceiverConfig, hw: Option<Hardware>, fix: Result<(Fix, Option<TimePulse>), String>, cfg: &Config, warn: &mut Vec<String>) -> Vec<Check> {
    let mut checks = Vec::new();

    // the navigation engine, against the settings config_nav_engine would apply (the fixed altitude and its variance are
    // left out: they only matter for 2D fixes, and the receiver does not take the variance from the settings message)...
    let mut nav = Mismatches::default();
    let exp_model = dynamic_model(cfg, "navigation engine:dynamic model", 2, warn);
    if rc.model != exp_model {
        nav.add(format!("dynamic model is {}, the configuration says {}", queries::dynamic_model_name(rc.model), queries::dynamic_model_name(exp_model)));
    }
    let exp_mode = fix_mode(cfg, "navigation engine:fix mode", 2, warn);
    if rc.mode != exp_mode {
        nav.add(format!("fix mode is {}, the configuration says {}", queries::fix_mode_name(rc.mode), queries::fix_mode_name(exp_mode)));
    }
    nav.num("minimum elevation", " degrees", rc.min_elev_deg as i64, cfg.int("navigation engine:minimum elevation", 20, -90, 90, warn));
    nav.num("position DoP mask", " (0.1)", (rc.p_dop * 10.0).round() as i64, scale_round(cfg.double("navigation engine:position dop mask", 10.0, 0.0, 6553.5, warn), 10.0));
    nav.num("time DoP mask", " (0.1)", (rc.t_dop * 10.0).round() as i64, scale_round(cfg.double("navigation engine:time dop mask", 10.0, 0.0, 6553.5, warn), 10.0));
    nav.num("position accuracy mask", " m", rc.p_acc_m as i64, cfg.int("navigation engine:position accuracy mask", 40, 0, 65535, warn));
    nav.num("time accuracy mask", " m", rc.t_acc_m as i64, cfg.int("navigation engine:time accuracy mask", 40, 0, 65535, warn));
    nav.num("static hold threshold", " cm/s", rc.static_hold_thresh_cm_s as i64, cfg.int("navigation engine:static hold threshold", 0, 0, 255, warn));
    nav.num("dynamic GNSS timeout", " s", rc.dgnss_timeout_s as i64, cfg.int("navigation engine:dynamic gnss timeout", 60, 0, 255, warn));
    nav.num("satellites above the C/No threshold", "", rc.cno_thresh_num_svs as i64, cfg.int("navigation engine:threshold above c/no", 8, 0, 255, warn));
    nav.num("C/No threshold", " dBHz", rc.cno_thresh_db_hz as i64, cfg.int("navigation engine:c/no threshold", 20, 0, 255, warn));
    nav.num("static hold max distance", " m", rc.static_hold_max_dist_m as i64, cfg.int("navigation engine:static hold max distance", 0, 0, 65535, warn));
    let exp_min_cno = crate::cfg_nav5_cfg::min_cno(cfg, warn);
    if exp_min_cno > 0 {
        match rc.min_cno {
            Some(got) => nav.num("minimum satellite C/No", " dBHz", got as i64, exp_min_cno as i64),
            None => nav.add(format!("minimum satellite C/No could not be read from the receiver, the configuration says {exp_min_cno} dBHz")),
        }
    }
    let exp_utc = utc_standard(cfg, "navigation engine:utc standard", 3, warn);
    if rc.utc_standard != exp_utc {
        nav.add(format!("UTC standard is {}, the configuration says {}", queries::utc_type_name(rc.utc_standard), queries::utc_type_name(exp_utc)));
    }
    checks.push(nav.into_check("Navigation engine", "matches the configuration".to_string()));

    // the time pulse, against the settings config_time_pulse would apply (flags 0x77: enabled, locked to GNSS, "locked"
    // set used, period and length (not frequency and duty cycle), aligned to the top of the second, rising edge, UTC grid)...
    let mut tp = Mismatches::default();
    tp.num("antenna cable delay", " ns", rc.ant_cable_delay_ns as i64, cfg.int("time pulse:antenna cable delay", 56, -32768, 32767, warn));
    tp.num("RF group delay", " ns", rc.rf_group_delay_ns as i64, cfg.int("time pulse:rf group delay", 20, -32768, 32767, warn));
    tp.num("unlocked pulse period", " us", rc.freq_period as i64, cfg.int("time pulse:unlocked pulse period", 1_000_000, 0, 2147483647, warn));
    tp.num("unlocked pulse length", " us", rc.pulse_len_ratio as i64, cfg.int("time pulse:unlocked pulse length", 0, 0, 2147483647, warn));
    tp.num("locked pulse period", " us", rc.freq_period_lock as i64, cfg.int("time pulse:locked pulse period", 1_000_000, 0, 2147483647, warn));
    tp.num("locked pulse length", " us", rc.pulse_len_ratio_lock as i64, cfg.int("time pulse:locked pulse length", 500_000, 0, 2147483647, warn));
    tp.num("user configurable delay", " ns", rc.user_config_delay as i64, cfg.int("time pulse:user configurable delay", 0, i32::MIN as i64, 2147483647, warn));
    tp.flag("time pulse 0 enabled", rc.time_pulse0_enabled, true);
    tp.flag("lock on GPS frequency", rc.lock_gps_freq, true);
    tp.flag("lock use other set", rc.locked_other_set, true);
    tp.flag("use frequency vs. period", rc.is_freq, false);
    tp.flag("use length vs. duty cycle", rc.is_length, true);
    tp.flag("align to top of second", rc.align_to_tow, true);
    tp.flag("polarity rising edge", rc.polarity, true);
    if rc.grid_utc_tnss != 0 {
        tp.add(format!("time grid is {}, expected UTC", queries::time_grid_name(rc.grid_utc_tnss)));
    }
    checks.push(tp.into_check("Time pulse settings", "matches the configuration".to_string()));

    // the NMEA messages, against the ones configure_for_timing would leave on...
    let mut nm = Mismatches::default();
    let mut on_list: Vec<&str> = Vec::new();
    // whether NMEA is sent at all comes first: the sentences chosen below mean nothing while it is off.  [NMEA] enabled
    // may be left unset (or not understood), to leave the receiver's setting alone...
    let exp_enabled = cfg.get("nmea:enabled").and_then(|_| {
        let (a, b) = (cfg.bool("nmea:enabled", false, warn), cfg.bool("nmea:enabled", true, &mut Vec::new()));
        (a == b).then_some(a)
    });
    if let Some(expected) = exp_enabled.filter(|e| *e != rc.nmea_enabled) {
        nm.add(format!("NMEA output is {}, the configuration says {}", if rc.nmea_enabled { "on" } else { "off" }, if expected { "on" } else { "off" }));
    }
    for (i, (name, key, default)) in NMEA_MSGS.iter().enumerate() {
        let expected = cfg.bool(key, *default, warn);
        let got = rc.nmea_msgs[i];
        if got != expected {
            nm.add(format!("{name} is {}, the configuration says {}", if got { "on" } else { "off" }, if expected { "on" } else { "off" }));
        }
        if expected { on_list.push(name); }
    }
    let nm_ok = if !rc.nmea_enabled {
        format!("off{} (sentences selected for when on: {})", if exp_enabled == Some(false) { ", as the configuration says" } else { "" },
                if on_list.is_empty() { "none".to_string() } else { on_list.join(", ") })
    } else if on_list.is_empty() {
        "matches the configuration (all off)".to_string()
    } else {
        format!("matches the configuration ({} on, the rest off)", on_list.join(", "))
    };
    checks.push(nm.into_check("NMEA output", nm_ok));

    // the satellite systems, against the ones config_satellites would set up...
    let mut sm = Mismatches::default();
    let mut sat_list: Vec<&str> = Vec::new();
    let exp = crate::cfg_gnss::Settings::from_config(cfg, warn);
    for got in &rc.gnss {
        let Some(want) = exp.for_id(got.id) else { continue };    // one that is not configured
        let sat = crate::nav_sat::gnss_name(got.id);
        let on_off = |b: bool| if b { "on" } else { "off" };
        if got.enabled != want.enabled {
            sm.add(format!("{sat} is {}, the configuration says {}", on_off(got.enabled), on_off(want.enabled)));
        }
        if !want.enabled { continue; }    // the channel limits of a system that is off do not matter
        if got.min_chnnls != want.min_ch {
            sm.add(format!("{sat} minimum channels is {}, the configuration says {}", got.min_chnnls, want.min_ch));
        }
        if got.max_chnnls != want.max_ch {
            sm.add(format!("{sat} maximum channels is {}, the configuration says {}", got.max_chnnls, want.max_ch));
        }
        sat_list.push(sat);
    }
    let sat_ok = format!("matches the configuration ({} on, the rest off)", if sat_list.is_empty() { "none".to_string() } else { sat_list.join(", ") });
    checks.push(sm.into_check("Satellites", sat_ok));

    // the receiver's hardware: the antenna supervisor and the interference monitor.  A short or open antenna, or jamming
    // that the receiver reports as a warning or worse, is a failure; a receiver without an antenna supervisor reports
    // "unknown", and one with the interference monitor off reports "unknown or monitoring off", neither a failure.
    // Older firmware may not answer, and then the check is skipped...
    checks.push(match hw {
        None => check("Hardware", Status::Skip, "the GPS did not answer UBX-MON-HW"),
        Some(h) => {
            let bad = h.antenna_status == 3 || h.antenna_status == 4 || h.jamming_state == 2 || h.jamming_state == 3;
            check("Hardware", if bad { Status::Fail } else { Status::Pass }, format!("antenna {} (power {}), jamming {}, noise {}, AGC {:.1}%",
                mon_hw::antenna_status_name(h.antenna_status), mon_hw::antenna_power_name(h.antenna_power),
                mon_hw::jamming_state_name(h.jamming_state), h.noise_per_ms, mon_hw::agc_percent(h.agc_count)))
        }
    });

    // now the live state...
    let (fix, pulse) = match fix {
        Ok(v) => v,
        Err(e) => {
            checks.push(check("Fix", Status::Fail, format!("no fix information from the GPS: {e}")));
            for name in ["Time", "Time accuracy", "Time pulse"] { checks.push(check(name, Status::Skip, "no fix information")); }
            return checks;
        }
    };
    checks.push(if fix.fix_valid {
        check("Fix", Status::Pass, format!("valid, {}, {} satellites used", if fix.fix_is_3d { "3D" } else { "2D" }, fix.number_of_satellites_used))
    } else {
        check("Fix", Status::Fail, format!("no valid fix ({} satellites used)", fix.number_of_satellites_used))
    });

    let time_good = fix.time_valid && fix.time_resolved && fix.date_valid;
    checks.push(if time_good {
        check("Time", Status::Pass, "valid and resolved")
    } else {
        check("Time", Status::Fail, if !fix.time_valid { "time not valid" } else if !fix.date_valid { "date not valid" } else { "time not resolved" })
    });

    checks.push(if !time_good {
        check("Time accuracy", Status::Skip, "the time is not valid")
    } else if fix.time_accuracy_ns <= MAX_TIME_ACCURACY_NS {
        check("Time accuracy", Status::Pass, format!("{} ns (limit {} ns)", fix.time_accuracy_ns, MAX_TIME_ACCURACY_NS))
    } else {
        check("Time accuracy", Status::Fail, format!("{} ns, above the {} ns limit", fix.time_accuracy_ns, MAX_TIME_ACCURACY_NS))
    });

    checks.push(match pulse {
        None => check("Time pulse", Status::Skip, "the GPS did not answer UBX-TIM-TP"),
        Some(t) if t.utc_base && t.utc_available => check("Time pulse", Status::Pass,
            format!("UTC time base, UTC parameters available, next edge quantization error {:+.3} ns", t.qerr_ps as f64 / 1000.0)),
        Some(t) => check("Time pulse", Status::Fail, format!("{} time base, UTC parameters {}",
            if t.utc_base { "UTC" } else { "GNSS" }, if t.utc_available { "available" } else { "not available" })),
    });
    checks
}

/// ubxCheckTiming(): asks the receiver for its configuration and its fix, then evaluates them.  An error means the
/// receiver could not be asked at all.  (A failed fix poll is a failed check, not an error.)
pub fn check_timing<T: Transport>(u: &mut Ubx<T>, cfg: &Config, warn: &mut Vec<String>, verbosity: i32) -> Result<Vec<Check>, Chain> {
    let rc = queries::get_config(u).map_err(|mut c| {
        c.insert(0, "problem getting the GPS configuration to check".to_string());
        c
    })?;
    // the hardware is an extra: older firmware may not answer, and then the check is skipped, not failed (at -vv the
    // reason is printed)...
    let hw = match queries::get_hardware(u) {
        Ok(h) => Some(h),
        Err(c) => {
            if verbosity >= 2 {
                println!("No hardware information (MON-HW) from the GPS: {}", c.into_iter().next().unwrap_or_default());
            }
            None
        }
    };
    let fix = queries::get_fix(u, verbosity).map_err(|c| c.into_iter().next().unwrap_or_default());
    Ok(evaluate(&rc, hw, fix, cfg, warn))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nav_pvt;

    /// A receiver set up as the defaults in gpsctl.conf's absence would set it (stationary, 3D only, the C program's defaults).
    fn matching_receiver() -> ReceiverConfig {
        ReceiverConfig {
            model: 2, mode: 2, min_elev_deg: 20, p_dop: 10.0, t_dop: 10.0, p_acc_m: 40, t_acc_m: 40,
            dgnss_timeout_s: 60, cno_thresh_num_svs: 8, cno_thresh_db_hz: 20, utc_standard: 3,
            ant_cable_delay_ns: 56, rf_group_delay_ns: 20, freq_period: 1_000_000, freq_period_lock: 1_000_000,
            pulse_len_ratio: 0, pulse_len_ratio_lock: 500_000, user_config_delay: 0,
            time_pulse0_enabled: true, lock_gps_freq: true, locked_other_set: true, is_freq: false, is_length: true,
            align_to_tow: true, polarity: true, grid_utc_tnss: 0,
            nmea_msgs: [false, false, false, false, true, false, false, false, true],
            nmea_enabled: true,
            gnss: [(0, 8, 16, true), (1, 1, 3, false), (2, 4, 8, true), (3, 8, 16, false), (6, 8, 14, true)].iter()
                .map(|&(id, min_chnnls, max_chnnls, enabled)| queries::GnssRec { id, min_chnnls, max_chnnls, enabled }).collect(),
            ..ReceiverConfig::default()
        }
    }

    fn pvt(valid: u8, tacc: u32) -> Fix {
        let mut b = vec![0u8; 92];
        b[4..6].copy_from_slice(&2026u16.to_le_bytes());
        b[6] = 11; b[7] = 21; b[8] = 13; b[9] = 5; b[10] = 5;
        b[11] = valid;
        b[12..16].copy_from_slice(&tacc.to_le_bytes());
        b[20] = 3; b[21] = 1; b[23] = 14;
        nav_pvt::decode(&b).unwrap()
    }

    fn good_hw() -> Option<Hardware> {
        Some(Hardware { antenna_status: 2, antenna_power: 1, jamming_state: 1, jamming_indicator: 0, noise_per_ms: 85, agc_count: 4285 })
    }

    fn good_pulse() -> Option<TimePulse> { Some(TimePulse { qerr_ps: -1681, utc_base: true, utc_available: true }) }

    fn find<'a>(checks: &'a [Check], name: &str) -> &'a Check { checks.iter().find(|c| c.name == name).unwrap() }

    #[test]
    fn a_matching_receiver_passes_everything() {
        let mut warn = vec![];
        let checks = evaluate(&matching_receiver(), good_hw(), Ok((pvt(7, 30), good_pulse())), &Config::new(), &mut warn);
        assert_eq!(checks.len(), 9);
        assert!(checks.iter().all(|c| c.status == Status::Pass), "{checks:?}");
        assert_eq!(find(&checks, "NMEA output").detail, "matches the configuration (RMC, ZDA on, the rest off)");
        assert_eq!(find(&checks, "Time pulse").detail, "UTC time base, UTC parameters available, next edge quantization error -1.681 ns");
        assert_eq!(find(&checks, "Hardware").detail, "antenna OK (power on), jamming OK, noise 85, AGC 52.3%");
        assert!(warn.is_empty());
    }

    fn nmea_check(on: bool, configured: Option<&str>) -> Check {
        let mut cfg = Config::new();
        if let Some(v) = configured { cfg.set("nmea:enabled", v); }
        let rc = ReceiverConfig { nmea_enabled: on, ..matching_receiver() };
        let checks = evaluate(&rc, good_hw(), Ok((pvt(7, 30), good_pulse())), &cfg, &mut vec![]);
        find(&checks, "NMEA output").clone()
    }

    #[test]
    fn nmea_output_off_is_not_reported_as_sending() {
        let off = nmea_check(false, Some("false"));
        assert_eq!(off.status, Status::Pass);
        assert_eq!(off.detail, "off, as the configuration says (sentences selected for when on: RMC, ZDA)");
        assert_eq!(nmea_check(false, None).detail, "off (sentences selected for when on: RMC, ZDA)");
        let wrong = nmea_check(false, Some("true"));
        assert_eq!(wrong.status, Status::Fail);
        assert_eq!(wrong.detail, "NMEA output is off, the configuration says on");
        assert_eq!(nmea_check(true, Some("false")).status, Status::Fail);
        assert_eq!(nmea_check(true, None).status, Status::Pass);
    }

    #[test]
    fn satellite_systems_are_compared() {
        let run = |rc: &ReceiverConfig, cfg: &Config| {
            find(&evaluate(rc, good_hw(), Ok((pvt(7, 30), good_pulse())), cfg, &mut vec![]), "Satellites").clone()
        };
        let good = run(&matching_receiver(), &Config::new());
        assert_eq!(good.detail, "matches the configuration (GPS, Galileo, GLONASS on, the rest off)");
        let mut rc = matching_receiver();
        rc.gnss[1].enabled = true;
        rc.gnss[2].max_chnnls = 6;
        rc.gnss[3].max_chnnls = 2;    // off, so its channels are not compared
        let wrong = run(&rc, &Config::new());
        assert_eq!(wrong.status, Status::Fail);
        assert_eq!(wrong.detail, "SBAS is on, the configuration says off; Galileo maximum channels is 6, the configuration says 8");
        // BeiDou and GLONASS both asked for: GLONASS wins unless BeiDou is preferred
        let mut cfg = Config::new();
        cfg.set("beidou:enabled", "true");
        assert_eq!(run(&matching_receiver(), &cfg).status, Status::Pass);
        cfg.set("gpsctl:prefer beidou to glonass if both enabled", "true");
        assert_eq!(run(&matching_receiver(), &cfg).detail, "BeiDou is off, the configuration says on; GLONASS is on, the configuration says off");
    }

    fn min_cno_check(rc_min: Option<u8>, configured: &str) -> Check {
        let mut cfg = Config::new();
        cfg.set("navigation engine:minimum satellite c/no", configured);
        let rc = ReceiverConfig { min_cno: rc_min, ..matching_receiver() };
        let checks = evaluate(&rc, good_hw(), Ok((pvt(7, 30), good_pulse())), &cfg, &mut vec![]);
        find(&checks, "Navigation engine").clone()
    }

    #[test]
    fn min_cno_is_checked_only_when_configured() {
        // not configured (0): whatever the receiver has (or wasn't asked) is fine
        assert_eq!(min_cno_check(None, "0").status, Status::Pass);
        assert_eq!(min_cno_check(Some(6), "0").status, Status::Pass);
        // configured and equal
        assert_eq!(min_cno_check(Some(25), "25").status, Status::Pass);
        // configured and different, or unreadable
        let c = min_cno_check(Some(6), "25");
        assert_eq!((c.status, c.detail.as_str()), (Status::Fail, "minimum satellite C/No is 6 dBHz, the configuration says 25 dBHz"));
        let c = min_cno_check(None, "25");
        assert_eq!((c.status, c.detail.as_str()), (Status::Fail, "minimum satellite C/No could not be read from the receiver, the configuration says 25 dBHz"));
    }

    fn hw_check(h: Option<Hardware>) -> Check {
        let checks = evaluate(&matching_receiver(), h, Ok((pvt(7, 30), good_pulse())), &Config::new(), &mut vec![]);
        find(&checks, "Hardware").clone()
    }

    #[test]
    fn the_hardware_check_fails_on_a_bad_antenna_or_jamming() {
        let good = good_hw().unwrap();
        // a short or open antenna, and jamming at warning or critical, fail
        for (status, state, fails) in [(2, 1, false), (0, 1, false), (1, 0, false), (3, 1, true), (4, 1, true), (2, 2, true), (2, 3, true), (3, 3, true), (1, 0, false)] {
            let c = hw_check(Some(Hardware { antenna_status: status, jamming_state: state, ..good }));
            assert_eq!(c.status, if fails { Status::Fail } else { Status::Pass }, "antenna {status}, jamming {state}: {c:?}");
        }
        assert_eq!(hw_check(Some(Hardware { antenna_status: 4, antenna_power: 0, ..good })).detail, "antenna open circuit (power off), jamming OK, noise 85, AGC 52.3%");
        assert_eq!(hw_check(Some(Hardware { jamming_state: 3, noise_per_ms: 0, agc_count: 8191, ..good })).detail, "antenna OK (power on), jamming critical, noise 0, AGC 100.0%");
        // no supervisor and no interference monitor is not a failure
        assert_eq!(hw_check(Some(Hardware { antenna_status: 1, antenna_power: 2, jamming_state: 0, agc_count: 0, ..good })).detail,
                   "antenna unknown (power unknown), jamming unknown or monitoring off, noise 85, AGC 0.0%");
        // codes the receiver does not define are named as such, and are not failures
        assert_eq!(hw_check(Some(Hardware { antenna_status: 9, antenna_power: 9, jamming_state: 9, ..good })).status, Status::Pass);
    }

    #[test]
    fn a_receiver_that_does_not_answer_mon_hw_is_skipped() {
        let c = hw_check(None);
        assert_eq!((c.status, c.detail.as_str()), (Status::Skip, "the GPS did not answer UBX-MON-HW"));
    }

    #[test]
    fn differences_are_described_and_the_rest_counted() {
        let mut rc = matching_receiver();
        rc.model = 4; rc.mode = 3; rc.min_elev_deg = 10; rc.p_acc_m = 50; rc.t_acc_m = 60;
        let checks = evaluate(&rc, good_hw(), Ok((pvt(7, 30), good_pulse())), &Config::new(), &mut vec![]);
        let nav = find(&checks, "Navigation engine");
        assert_eq!(nav.status, Status::Fail);
        assert_eq!(nav.detail, "dynamic model is Automotive, the configuration says Stationary; fix mode is Auto 2D/3D, \
the configuration says 3D only; minimum elevation is 10 degrees, the configuration says 20 degrees; and 2 more differ");
    }

    #[test]
    fn the_configuration_file_is_what_is_compared() {
        let mut cfg = Config::new();
        cfg.set("navigation engine:dynamic model", "4");
        cfg.set("nmea:gga", "yes");
        cfg.set("time pulse:antenna cable delay", "70");
        let checks = evaluate(&matching_receiver(), good_hw(), Ok((pvt(7, 30), good_pulse())), &cfg, &mut vec![]);
        assert_eq!(find(&checks, "Navigation engine").detail, "dynamic model is Stationary, the configuration says Automotive");
        assert_eq!(find(&checks, "NMEA output").detail, "GGA is off, the configuration says on");
        assert_eq!(find(&checks, "Time pulse settings").detail, "antenna cable delay is 56 ns, the configuration says 70 ns");
    }

    #[test]
    fn time_pulse_flags_and_grid_are_checked() {
        let mut rc = matching_receiver();
        rc.is_freq = true; rc.align_to_tow = false; rc.grid_utc_tnss = 1;
        let checks = evaluate(&rc, good_hw(), Ok((pvt(7, 30), good_pulse())), &Config::new(), &mut vec![]);
        assert_eq!(find(&checks, "Time pulse settings").detail,
            "use frequency vs. period is yes, expected no; align to top of second is no, expected yes; time grid is GPS, expected UTC");
    }

    #[test]
    fn live_state_failures_and_skips() {
        let rc = matching_receiver();
        // no valid time: accuracy is skipped, not judged
        let checks = evaluate(&rc, good_hw(), Ok((pvt(1, 30), None)), &Config::new(), &mut vec![]);
        assert_eq!(find(&checks, "Time").detail, "time not valid");
        assert_eq!(find(&checks, "Time accuracy").status, Status::Skip);
        assert_eq!(find(&checks, "Time pulse").status, Status::Skip);
        // accuracy: at the limit passes, above it fails
        let checks = evaluate(&rc, good_hw(), Ok((pvt(7, 1000), good_pulse())), &Config::new(), &mut vec![]);
        assert_eq!(find(&checks, "Time accuracy").status, Status::Pass);
        let checks = evaluate(&rc, good_hw(), Ok((pvt(7, 1001), good_pulse())), &Config::new(), &mut vec![]);
        assert_eq!(find(&checks, "Time accuracy").detail, "1001 ns, above the 1000 ns limit");
        // a GNSS time base fails
        let gnss = Some(TimePulse { qerr_ps: 2500, utc_base: false, utc_available: true });
        let checks = evaluate(&rc, good_hw(), Ok((pvt(7, 30), gnss)), &Config::new(), &mut vec![]);
        assert_eq!(find(&checks, "Time pulse").detail, "GNSS time base, UTC parameters available");
    }

    #[test]
    fn a_failed_fix_poll_is_a_failed_check_and_skips_the_rest() {
        let checks = evaluate(&matching_receiver(), good_hw(), Err("Problem receiving poll response".to_string()), &Config::new(), &mut vec![]);
        assert_eq!(checks.len(), 9);
        assert_eq!(find(&checks, "Fix").detail, "no fix information from the GPS: Problem receiving poll response");
        assert_eq!(checks.iter().filter(|c| c.status == Status::Skip).count(), 3);
        assert_eq!(find(&checks, "Hardware").status, Status::Pass);
        assert_eq!(checks.iter().filter(|c| c.status == Status::Fail).count(), 1);
    }
}
