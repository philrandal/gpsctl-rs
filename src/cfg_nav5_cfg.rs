//! CFG-NAV5 as gpsctl's ubxConfigNavEngine() changes it: poll, overwrite the configured fields (keeping the bytes it
//! doesn't touch exactly as the receiver reported them), send back.  (`Nav5` in lib.rs builds a body from scratch.)

use crate::cfg_nmea::frame;
use crate::config::Config;
use crate::scale_round;

pub const CLASS: u8 = 0x06;
pub const ID: u8 = 0x24;
pub const MIN_LEN: usize = 36;

pub fn poll_frame() -> Vec<u8> { frame(CLASS, ID, &[]) }

/// CFG-NAVX5, of which only minCNO (offset 12) is used.
pub const NAVX5_ID: u8 = 0x23;
pub const NAVX5_MIN_LEN: usize = 40;
pub const MIN_CNO_KEY: &str = "navigation engine:minimum satellite c/no";

/// getConfigMinCno(): the minimum signal strength (C/No, dBHz) a satellite needs to be used.  0, the default, leaves the
/// receiver's own value alone and sends no CFG-NAVX5 message at all.  (NAV5's "c/no threshold" is a different thing.)
pub fn min_cno(cfg: &Config, warn: &mut Vec<String>) -> u8 {
    cfg.int(MIN_CNO_KEY, 0, 0, 255, warn) as u8
}

/// ubxConfigMinCno(): the polled CFG-NAVX5 with only minCNO applied (mask1 bit 3, no mask2), everything else as the
/// receiver reported it.
pub fn apply_navx5(polled: &[u8], min_cno: u8) -> Result<Vec<u8>, String> {
    if polled.len() < NAVX5_MIN_LEN {
        return Err(format!("unexpected CFG-NAVX5 message body size: {} bytes", polled.len()));
    }
    let mut b = polled.to_vec();
    b[2..4].copy_from_slice(&0x0008u16.to_le_bytes());
    b[4..8].copy_from_slice(&0u32.to_le_bytes());
    b[12] = min_cno;
    Ok(frame(CLASS, NAVX5_ID, &b))
}

/// The names a dynamic model may be written as (the first ten are the ones the warning mentions; the long spellings are
/// what -Q config prints).
const DYNAMIC_MODEL_NAMES: [(&str, i64); 13] = [
    ("Portable", 0), ("Stationary", 2), ("Pedestrian", 3), ("Automotive", 4), ("Sea", 5), ("Air1G", 6), ("Air2G", 7), ("Air4G", 8),
    ("Watch", 9), ("Bike", 10),
    ("Air (less than 1G acceleration)", 6), ("Air (less than 2G acceleration)", 7), ("Air (less than 4G acceleration)", 8),
];
const FIX_MODE_NAMES: [(&str, i64); 3] = [("2D only", 1), ("3D only", 2), ("Auto 2D/3D", 3)];
const UTC_STANDARD_NAMES: [(&str, i64); 4] = [("Auto", 0), ("USNO", 3), ("GLONASS", 6), ("BeiDou", 7)];

/// getConfigDynamicModel(): a number, 0 (portable) and 2..10 only (1 is not used), or a name.
pub(crate) fn dynamic_model(cfg: &Config, key: &str, default: i64, warn: &mut Vec<String>) -> u8 {
    let m = cfg.choice(key, default, 0, 10, &DYNAMIC_MODEL_NAMES, 10, warn);
    if m == 1 {
        warn.push(format!("{key} = {m} is not one of the dynamic models u-blox defines; using the default ({default})"));
        return default as u8;
    }
    m as u8
}

/// getConfigFixMode(): a number from 1 to 3, or a name.
pub(crate) fn fix_mode(cfg: &Config, key: &str, default: i64, warn: &mut Vec<String>) -> u8 {
    cfg.choice(key, default, 1, 3, &FIX_MODE_NAMES, 3, warn) as u8
}

/// getConfigUTCStandard(): a number, 0, 3, 5, 6, 7, 8 or 9 only, or one of the four names that are documented for the M8.
pub(crate) fn utc_standard(cfg: &Config, key: &str, default: i64, warn: &mut Vec<String>) -> u8 {
    let u = cfg.choice(key, default, 0, 255, &UTC_STANDARD_NAMES, 4, warn);
    match u {
        0 | 3 | 5 | 6 | 7 | 8 | 9 => u as u8,
        _ => {
            warn.push(format!("{key} = {u} is not a UTC standard u-blox defines (0, 3, 5, 6, 7, 8 or 9); using the default ({default})"));
            default as u8
        }
    }
}

pub fn apply(polled: &[u8], cfg: &Config, warn: &mut Vec<String>) -> Result<Vec<u8>, String> {
    if polled.len() < MIN_LEN {
        return Err(format!("unexpected CFG-NAV5 message body size: {} bytes", polled.len()));
    }
    let mut b = polled.to_vec();
    let i = |key: &str, d: i64, lo: i64, hi: i64, w: &mut Vec<String>| cfg.int(key, d, lo, hi, w);
    b[0..2].copy_from_slice(&0x05F7u16.to_le_bytes());
    b[2] = dynamic_model(cfg, "navigation engine:dynamic model", 2, warn); // Stationary
    b[3] = fix_mode(cfg, "navigation engine:fix mode", 2, warn); // Only3D
    b[4..8].copy_from_slice(&(scale_round(cfg.double("navigation engine:fixed altitude (2d)", 0.0, -21474836.48, 21474836.47, warn), 100.0) as u32).to_le_bytes());
    b[8..12].copy_from_slice(&(scale_round(cfg.double("navigation engine:fixed altitude variance (2d)", 0.0, 0.0, 429496.7295, warn), 10000.0) as u32).to_le_bytes());
    b[12] = i("navigation engine:minimum elevation", 20, -90, 90, warn) as u8;
    b[14..16].copy_from_slice(&(scale_round(cfg.double("navigation engine:position dop mask", 10.0, 0.0, 6553.5, warn), 10.0) as u16).to_le_bytes());
    b[16..18].copy_from_slice(&(scale_round(cfg.double("navigation engine:time dop mask", 10.0, 0.0, 6553.5, warn), 10.0) as u16).to_le_bytes());
    b[18..20].copy_from_slice(&(i("navigation engine:position accuracy mask", 40, 0, 65535, warn) as u16).to_le_bytes());
    b[20..22].copy_from_slice(&(i("navigation engine:time accuracy mask", 40, 0, 65535, warn) as u16).to_le_bytes());
    b[22] = i("navigation engine:static hold threshold", 0, 0, 255, warn) as u8;
    b[23] = i("navigation engine:dynamic gnss timeout", 60, 0, 255, warn) as u8;
    b[24] = i("navigation engine:threshold above c/no", 8, 0, 255, warn) as u8;
    b[25] = i("navigation engine:c/no threshold", 20, 0, 255, warn) as u8;
    b[28..30].copy_from_slice(&(i("navigation engine:static hold max distance", 0, 0, 65535, warn) as u16).to_le_bytes());
    b[30] = utc_standard(cfg, "navigation engine:utc standard", 3, warn); // USNO_UTC
    Ok(frame(CLASS, ID, &b))
}

#[cfg(test)]
mod name_tests {
    use super::*;

    fn cfg(text: &str) -> Config { Config::parse_ini(text) }

    #[test]
    fn navx5_applies_only_min_cno() {
        let mut polled = vec![0xAAu8; 40];
        polled[0] = 2; // version
        let f = apply_navx5(&polled, 25).unwrap();
        let body = &f[6..f.len() - 2];
        assert_eq!((f[2], f[3]), (0x06, 0x23));
        assert_eq!(body.len(), 40);
        assert_eq!(&body[2..8], &[0x08, 0, 0, 0, 0, 0]);
        assert_eq!(body[12], 25);
        for (i, v) in body.iter().enumerate() {
            if !(2..8).contains(&i) && i != 12 { assert_eq!(*v, polled[i], "byte {i}"); }
        }
        assert!(apply_navx5(&polled[..39], 25).unwrap_err().contains("39 bytes"));
    }

    #[test]
    fn min_cno_defaults_to_off_and_reads_the_key() {
        let mut w = vec![];
        assert_eq!(min_cno(&cfg("[navigation engine]\n"), &mut w), 0);
        assert_eq!(min_cno(&cfg("[navigation engine]\nminimum satellite c/no = 25\n"), &mut w), 25);
        assert!(w.is_empty());
        assert_eq!(min_cno(&cfg("[navigation engine]\nminimum satellite c/no = 300\n"), &mut w), 0);
        assert_eq!(w.len(), 1);
    }

    #[test]
    fn dynamic_model_by_name_or_number() {
        let mut w = Vec::new();
        for (text, want) in [("Portable", 0), ("stationary", 2), ("  PEDESTRIAN ", 3), ("Automotive", 4), ("Sea", 5), ("Air1G", 6), ("air2g", 7),
                             ("Air4G", 8), ("Watch", 9), ("Bike", 10), ("Air (less than 2G acceleration)", 7), ("\"Sea\"", 5), ("4", 4), ("0x6", 6)] {
            let c = cfg(&format!("[navigation engine]\ndynamic model = {text}\n"));
            assert_eq!(dynamic_model(&c, "navigation engine:dynamic model", 2, &mut w), want, "{text:?}");
        }
        assert!(w.is_empty(), "{w:?}");
    }

    #[test]
    fn fix_mode_and_utc_standard_by_name_or_number() {
        let mut w = Vec::new();
        for (text, want) in [("2D only", 1), ("3d ONLY", 2), ("auto 2d/3d", 3), ("1", 1), ("3", 3)] {
            let c = cfg(&format!("[navigation engine]\nfix mode = {text}\n"));
            assert_eq!(fix_mode(&c, "navigation engine:fix mode", 2, &mut w), want, "{text:?}");
        }
        for (text, want) in [("Auto", 0), ("usno", 3), ("GLONASS", 6), ("BeiDou", 7), ("0", 0), ("3", 3), ("5", 5), ("9", 9)] {
            let c = cfg(&format!("[navigation engine]\nutc standard = {text}\n"));
            assert_eq!(utc_standard(&c, "navigation engine:utc standard", 3, &mut w), want, "{text:?}");
        }
        assert!(w.is_empty(), "{w:?}");
    }

    #[test]
    fn an_unknown_name_gives_the_default_and_a_warning() {
        let mut w = Vec::new();
        let c = cfg("[navigation engine]\ndynamic model = Stationery\nfix mode = 3D\nutc standard = EU\n[gpsctl]\nsync method = u\n");
        assert_eq!(dynamic_model(&c, "navigation engine:dynamic model", 2, &mut w), 2);
        assert_eq!(fix_mode(&c, "navigation engine:fix mode", 2, &mut w), 2);
        assert_eq!(utc_standard(&c, "navigation engine:utc standard", 3, &mut w), 3);
        assert_eq!(c.choice("gpsctl:sync method", 3, 1, 3, &[("ascii", 1), ("nmea", 2), ("ubx", 3)], 3, &mut w), 3);
        assert_eq!(w, vec![
            "navigation engine:dynamic model = \"Stationery\" is not a number or a recognised name (use Portable, Stationary, Pedestrian, Automotive, Sea, Air1G, Air2G, Air4G, Watch, Bike); using the default (Stationary)".to_string(),
            "navigation engine:fix mode = \"3D\" is not a number or a recognised name (use 2D only, 3D only, Auto 2D/3D); using the default (3D only)".to_string(),
            "navigation engine:utc standard = \"EU\" is not a number or a recognised name (use Auto, USNO, GLONASS, BeiDou); using the default (USNO)".to_string(),
            "gpsctl:sync method = \"u\" is not a number or a recognised name (use ascii, nmea, ubx); using the default (ubx)".to_string(),
        ]);
    }

    #[test]
    fn numbers_are_checked_as_before() {
        let mut w = Vec::new();
        let c = cfg("[navigation engine]\ndynamic model = 1\nfix mode = 4\nutc standard = 4\n");
        assert_eq!(dynamic_model(&c, "navigation engine:dynamic model", 2, &mut w), 2);
        assert_eq!(fix_mode(&c, "navigation engine:fix mode", 2, &mut w), 2);
        assert_eq!(utc_standard(&c, "navigation engine:utc standard", 3, &mut w), 3);
        assert_eq!(w.len(), 3, "{w:?}");
        assert!(w[0].contains("is not one of the dynamic models"), "{}", w[0]);
        assert!(w[1].contains("is outside 1..3"), "{}", w[1]);
        assert!(w[2].contains("is not a UTC standard u-blox defines"), "{}", w[2]);
    }
}
