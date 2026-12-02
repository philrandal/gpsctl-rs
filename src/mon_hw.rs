//! UBX MON-HW (class 0x0A, id 0x09): the receiver's hardware status.  Mirrors gpsctl's ubxGetHardware(): the antenna
//! supervisor (status and power), the interference monitor (state and the continuous-wave indicator), the noise level and
//! the automatic gain control.  A u-blox 8 sends 60 bytes; shorter bodies are rejected, and only the fields up to offset
//! 46 are used.

pub const CLASS: u8 = 0x0A;
pub const ID: u8 = 0x09;
pub const BODY_LEN: usize = 60;
/// The automatic gain control count runs from 0 to this value (which is 100%).
pub const AGC_MAX: u32 = 8191;

/// The receiver's own codes; the `*_name` functions below give the words.
#[derive(Debug, PartialEq, Clone, Copy, Default)]
pub struct Hardware {
    /// 0 initializing, 1 unknown, 2 OK, 3 short circuit, 4 open circuit
    pub antenna_status: u32,
    /// 0 off, 1 on, 2 unknown
    pub antenna_power: u32,
    /// 0 unknown or monitoring off, 1 OK, 2 warning, 3 critical
    pub jamming_state: u32,
    /// continuous-wave jamming, 0 (none) to 255 (strong)
    pub jamming_indicator: u32,
    /// noise level measured by the receiver core
    pub noise_per_ms: u32,
    /// automatic gain control, 0 to 8191
    pub agc_count: u32,
}

#[derive(Debug, PartialEq)]
pub struct BadBodySize(pub usize);

pub fn decode(body: &[u8]) -> Result<Hardware, BadBodySize> {
    if body.len() < BODY_LEN {
        return Err(BadBodySize(body.len()));
    }
    let u16_ = |o: usize| u16::from_le_bytes([body[o], body[o + 1]]) as u32;
    Ok(Hardware {
        noise_per_ms: u16_(16),
        agc_count: u16_(18),
        antenna_status: body[20] as u32,
        antenna_power: body[21] as u32,
        jamming_state: ((body[22] >> 2) & 3) as u32,
        jamming_indicator: body[45] as u32,
    })
}

/// The words for the receiver's codes (anything not listed is "undefined"), as ubxAntennaStatusName() and friends.
pub fn antenna_status_name(status: u32) -> &'static str {
    match status {
        0 => "initializing",
        1 => "unknown",
        2 => "OK",
        3 => "short circuit",
        4 => "open circuit",
        _ => "undefined",
    }
}

pub fn antenna_power_name(power: u32) -> &'static str {
    match power {
        0 => "off",
        1 => "on",
        2 => "unknown",
        _ => "undefined",
    }
}

pub fn jamming_state_name(state: u32) -> &'static str {
    match state {
        0 => "unknown or monitoring off",
        1 => "OK",
        2 => "warning",
        3 => "critical",
        _ => "undefined",
    }
}

/// The AGC count as a percentage of its range.
pub fn agc_percent(agc_count: u32) -> f64 {
    agc_count as f64 * 100.0 / AGC_MAX as f64
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body(noise: u16, agc: u16, status: u8, power: u8, flags: u8, indicator: u8) -> Vec<u8> {
        let mut b = vec![0u8; BODY_LEN];
        b[16..18].copy_from_slice(&noise.to_le_bytes());
        b[18..20].copy_from_slice(&agc.to_le_bytes());
        b[20] = status; b[21] = power; b[22] = flags; b[45] = indicator;
        b
    }

    #[test]
    fn fields_come_from_the_right_offsets() {
        let h = decode(&body(85, 4285, 2, 1, 1 << 2, 7)).unwrap();
        assert_eq!(h, Hardware { antenna_status: 2, antenna_power: 1, jamming_state: 1, jamming_indicator: 7, noise_per_ms: 85, agc_count: 4285 });
    }

    #[test]
    fn the_jamming_state_is_bits_2_and_3_of_the_flags_only() {
        // rtcCalib (bit 0), safeBoot (bit 1) and xtalAbsent (bit 4) must not leak into it
        for (flags, want) in [(0x00u8, 0u32), (0x04, 1), (0x08, 2), (0x0C, 3), (0x13, 0), (0x17, 1), (0x1B, 2), (0x1F, 3), (0xF3, 0)] {
            assert_eq!(decode(&body(0, 0, 0, 0, flags, 0)).unwrap().jamming_state, want, "flags {flags:#04x}");
        }
    }

    #[test]
    fn extreme_values_decode_whole() {
        let h = decode(&body(0xFFFF, 8191, 4, 2, 0x0C, 255)).unwrap();
        assert_eq!((h.noise_per_ms, h.agc_count, h.jamming_indicator), (65535, 8191, 255));
        assert_eq!(agc_percent(8191), 100.0);
        assert_eq!(agc_percent(0), 0.0);
    }

    #[test]
    fn short_bodies_are_rejected_and_longer_ones_accepted() {
        assert_eq!(decode(&[0u8; 59]), Err(BadBodySize(59)));
        assert_eq!(decode(&[]), Err(BadBodySize(0)));
        assert!(decode(&[0u8; 64]).is_ok());
    }

    #[test]
    fn names() {
        assert_eq!(antenna_status_name(0), "initializing");
        assert_eq!(antenna_status_name(2), "OK");
        assert_eq!(antenna_status_name(3), "short circuit");
        assert_eq!(antenna_status_name(4), "open circuit");
        assert_eq!(antenna_status_name(5), "undefined");
        assert_eq!(antenna_power_name(1), "on");
        assert_eq!(antenna_power_name(9), "undefined");
        assert_eq!(jamming_state_name(0), "unknown or monitoring off");
        assert_eq!(jamming_state_name(3), "critical");
        assert_eq!(jamming_state_name(4), "undefined");
    }
}
