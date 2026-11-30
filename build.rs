// Build script: records when and with what this binary was built, for `gpsctl --version`.  Std only, like the rest of
// the crate.  Cargo runs it again when the sources or SOURCE_DATE_EPOCH change, so the date follows the last real build.
//
//   GPSCTL_BUILD_DATE  "yyyy-mm-dd hh:mm:ss UTC" (SOURCE_DATE_EPOCH, if set, gives a reproducible date)
//   GPSCTL_RUSTC       the version number of the compiler, from `$RUSTC --version`

use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

// Days since 1970-01-01 to (year, month, day), proleptic Gregorian calendar (Howard Hinnant's civil_from_days).
fn civil_from_days(z: i64) -> (i64, i64, i64) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

fn main() {
    println!("cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=Cargo.toml");
    println!("cargo:rerun-if-changed=src");
    let secs = std::env::var("SOURCE_DATE_EPOCH").ok().and_then(|s| s.trim().parse::<i64>().ok()).unwrap_or_else(|| {
        SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0)
    });
    let (y, m, d) = civil_from_days(secs.div_euclid(86_400));
    let t = secs.rem_euclid(86_400);
    println!("cargo:rustc-env=GPSCTL_BUILD_DATE={y:04}-{m:02}-{d:02} {:02}:{:02}:{:02} UTC", t / 3600, t % 3600 / 60, t % 60);

    let rustc = std::env::var("RUSTC").unwrap_or_else(|_| "rustc".to_string());
    let version = Command::new(rustc).arg("--version").output().ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .and_then(|s| s.split_whitespace().nth(1).map(str::to_string))   // "rustc 1.88.0 (hash date)" -> "1.88.0"
        .unwrap_or_else(|| "unknown".to_string());
    println!("cargo:rustc-env=GPSCTL_RUSTC={version}");
}
