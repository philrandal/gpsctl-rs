//! gpsfeed's query port (`-q PATH`, or `[gpsfeed] query port`): a pseudo-terminal that gpsctl can use as its port while
//! gpsfeed holds the receiver's.  The receiver's bytes are copied to it, and what a client writes goes to the receiver only
//! if it is a UBX *poll* (a read-only request); a set, save or reset is refused with a UBX-ACK-NAK, preceded by a
//! UBX-INF-NOTICE that says why, so the client fails at once.  Anything that is not a complete, checksum-valid UBX frame is
//! dropped.  The twin of the query port in gpsfeed.c.  std only, plus the libc pty calls std already links.
use crate::gpsfeed::{frame, UbxParser};
use std::fs::File;
use std::io::{ErrorKind, Read, Write};
use std::os::unix::fs::{MetadataExt, PermissionsExt};
use std::os::unix::io::FromRawFd;

extern "C" {
    fn posix_openpt(flags: i32) -> i32;
    fn grantpt(fd: i32) -> i32;
    fn unlockpt(fd: i32) -> i32;
    fn ptsname_r(fd: i32, buf: *mut u8, len: usize) -> i32;
    fn tcgetattr(fd: i32, termios: *mut u8) -> i32;
    fn tcsetattr(fd: i32, optional_actions: i32, termios: *const u8) -> i32;
    fn cfmakeraw(termios: *mut u8);
}
// Linux values
const O_RDWR: i32 = 2;
const O_NOCTTY: i32 = 0o400;
const O_NONBLOCK: i32 = 0o4000;
const O_CLOEXEC: i32 = 0o2000000;
const TCSANOW: i32 = 0;

/// A poll asks the receiver for something and changes nothing.  Class 0x01 NAV, 0x0A MON, 0x0D TIM: an empty message is a
/// poll (except NAV-RESETODO, which is a command).  Class 0x06 CFG: empty, or the one-byte (PRT, INF, TP5) or two-byte
/// (MSG) forms that name what to poll.  Everything else (rate changes, resets, saves, ...) is refused.
pub fn query_allowed(cls: u8, id: u8, len: usize) -> bool {
    match cls {
        0x01 => len == 0 && id != 0x10,
        0x0A | 0x0D => len == 0,
        0x06 => match len {
            0 => true,
            1 => id == 0x00 || id == 0x02 || id == 0x31,
            2 => id == 0x01,
            _ => false,
        },
        _ => false,
    }
}

/// What the client is sent for a refused command: a UBX-INF-NOTICE with the reason, then the UBX-ACK-NAK.  gpsctl keeps
/// INF text that starts with "gpsfeed" and shows it after "Received a NAK".
pub fn refusal(cls: u8, id: u8) -> Vec<u8> {
    let note = format!("gpsfeed query port: only polls are allowed (refused {cls:02x}-{id:02x})");
    let mut out = frame(0x04, 0x02, note.as_bytes());
    out.extend(frame(0x05, 0x00, &[cls, id]));
    out
}

/// The group id for a group name, from /etc/group (std has no getgrnam).
fn gid_of(name: &str) -> Option<u32> {
    let text = std::fs::read_to_string("/etc/group").ok()?;
    text.lines().find_map(|l| {
        let mut f = l.split(':');
        if f.next()? == name {
            f.nth(1)?.parse().ok()
        } else {
            None
        }
    })
}

pub struct QueryPort {
    master: File,
    link: String,
    parser: UbxParser,
}

impl QueryPort {
    /// Makes the pty and a symlink at `link` to its slave side.  The slave is group `group` (a name), else the group of the
    /// receiver's own port `port_path`, mode 0660: gpsfeed runs as root, so a pty is otherwise root:tty 0620 and nobody else
    /// could open it.  Returns the port and any warning to show.
    pub fn open(link: &str, port_path: &str, group: Option<&str>) -> Result<(QueryPort, Option<String>), String> {
        let fd = unsafe { posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC) };
        if fd < 0 {
            return Err(std::io::Error::last_os_error().to_string());
        }
        let master = unsafe { File::from_raw_fd(fd) };
        let mut name = [0u8; 128];
        if unsafe { grantpt(fd) } < 0 || unsafe { unlockpt(fd) } < 0 || unsafe { ptsname_r(fd, name.as_mut_ptr(), name.len()) } != 0 {
            return Err(std::io::Error::last_os_error().to_string());
        }
        let n = name.iter().position(|&b| b == 0).unwrap_or(0);
        let slave = String::from_utf8_lossy(&name[..n]).to_string();
        // raw, so the client's own bytes are not echoed back at it (the settings stay while the master is open)
        let mut t = [0u8; 128]; // bigger than any struct termios
        unsafe {
            if tcgetattr(fd, t.as_mut_ptr()) == 0 {
                cfmakeraw(t.as_mut_ptr());
                tcsetattr(fd, TCSANOW, t.as_ptr());
            }
        }
        let mut warning = None;
        let mut gid = None;
        if let Some(g) = group.filter(|g| !g.is_empty()) {
            gid = gid_of(g);
            if gid.is_none() {
                warning = Some(format!("gpsfeed: [gpsfeed] query group \"{g}\" is not a group; using the port's"));
            }
        }
        if gid.is_none() {
            gid = std::fs::metadata(port_path).ok().map(|m| m.gid());
        }
        if let Some(g) = gid {
            if std::os::unix::fs::chown(&slave, None, Some(g)).is_ok() {
                let _ = std::fs::set_permissions(&slave, std::fs::Permissions::from_mode(0o660));
            }
        }
        let _ = std::fs::remove_file(link);
        std::os::unix::fs::symlink(&slave, link).map_err(|e| e.to_string())?;
        Ok((QueryPort { master, link: link.to_string(), parser: UbxParser::new() }, warning))
    }

    /// Copies bytes from the receiver to the client, if there is one (with nobody connected they just fall away).
    pub fn to_client(&mut self, bytes: &[u8]) {
        let _ = self.master.write(bytes);
    }

    /// Takes what the client has written: permitted polls go to the receiver through `send`, the rest are refused.  `port_ok`
    /// is false while the receiver's data is garbled: polls are then dropped, as they would only make frame errors.
    pub fn service(&mut self, port_ok: bool, verbose: u32, send: &mut dyn FnMut(&[u8]) -> Result<(), String>) {
        let mut buf = [0u8; 256];
        let n = match self.master.read(&mut buf) {
            Ok(n) => n,
            Err(e) if e.kind() == ErrorKind::WouldBlock || e.kind() == ErrorKind::Interrupted => return,
            Err(_) => {
                self.parser.reset(); // the client went away (the slave side closed)
                return;
            }
        };
        for &c in &buf[..n] {
            if !self.parser.active() {
                if c == 0xB5 {
                    self.parser.start();
                }
                continue;
            }
            if !self.parser.feed(c) {
                continue;
            }
            let (cls, id, len) = (self.parser.cls, self.parser.id, self.parser.len);
            if query_allowed(cls, id, len) {
                if !port_ok {
                    if verbose > 0 {
                        eprintln!("gpsfeed: query {cls:02x}-{id:02x} not sent: the port is not delivering valid data");
                    }
                    continue;
                }
                if verbose > 1 {
                    eprintln!("gpsfeed: query {cls:02x}-{id:02x} sent to the receiver");
                }
                let _ = send(&frame(cls, id, &self.parser.payload[..len]));
            } else {
                if verbose > 0 {
                    eprintln!("gpsfeed: query {cls:02x}-{id:02x} ({len} bytes) refused: only polls are allowed");
                }
                self.to_client(&refusal(cls, id));
            }
        }
    }
}

impl Drop for QueryPort {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.link);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::fs::OpenOptionsExt;

    #[test]
    fn only_polls_are_allowed() {
        assert!(query_allowed(0x0A, 0x04, 0)); // MON-VER
        assert!(query_allowed(0x01, 0x07, 0)); // NAV-PVT
        assert!(query_allowed(0x0D, 0x01, 0)); // TIM-TP
        assert!(query_allowed(0x06, 0x3E, 0)); // CFG-GNSS
        assert!(query_allowed(0x06, 0x00, 1)); // CFG-PRT poll
        assert!(query_allowed(0x06, 0x31, 1)); // CFG-TP5 poll
        assert!(query_allowed(0x06, 0x01, 2)); // CFG-MSG poll
        assert!(!query_allowed(0x06, 0x01, 3)); // CFG-MSG set
        assert!(!query_allowed(0x06, 0x00, 20)); // CFG-PRT set
        assert!(!query_allowed(0x06, 0x09, 13)); // CFG-CFG
        assert!(!query_allowed(0x06, 0x04, 4)); // CFG-RST
        assert!(!query_allowed(0x06, 0x02, 2)); // CFG-INF, wrong length
        assert!(!query_allowed(0x01, 0x10, 0)); // NAV-RESETODO is a command
        assert!(!query_allowed(0x09, 0x14, 0)); // UPD, LOG and the rest
        assert!(!query_allowed(0x05, 0x01, 0)); // ACK
    }

    fn read_all(f: &mut File) -> Vec<u8> {
        let mut out = Vec::new();
        let mut buf = [0u8; 512];
        while let Ok(n) = f.read(&mut buf) {
            if n == 0 { break; }
            out.extend_from_slice(&buf[..n]);
        }
        out
    }

    /// A real pty: a client opens the link, writes a poll and a set; the poll reaches the receiver side, the set is refused,
    /// and what the receiver sends comes back to the client.
    #[test]
    fn a_client_gets_polls_through_and_is_refused_the_rest() {
        let dir = std::env::temp_dir().join(format!("gpsfeed-qp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let link = dir.join("q.tty").to_string_lossy().to_string();
        let (mut qp, warning) = QueryPort::open(&link, "/dev/null", None).unwrap();
        assert!(warning.is_none());
        let mut client = std::fs::OpenOptions::new().read(true).write(true).custom_flags(0o4000).open(&link).unwrap();
        // the client's bytes: garbage, a poll (MON-VER), a bad-checksum poll, a set (CFG-CFG with 13 bytes), a poll (NAV-PVT)
        let mut bad = frame(0x0A, 0x04, &[]);
        *bad.last_mut().unwrap() ^= 0xFF;
        let mut wire = vec![0x00, 0xB5, 0x01, 0xFF];
        wire.extend(frame(0x0A, 0x04, &[]));
        wire.extend(bad);
        wire.extend(frame(0x06, 0x09, &[0; 13]));
        wire.extend(frame(0x01, 0x07, &[]));
        client.write_all(&wire).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        let mut sent: Vec<u8> = Vec::new();
        qp.service(true, 0, &mut |b| { sent.extend_from_slice(b); Ok(()) });
        let mut want = frame(0x0A, 0x04, &[]);
        want.extend(frame(0x01, 0x07, &[]));
        assert_eq!(sent, want, "only the two valid polls reach the receiver");
        std::thread::sleep(std::time::Duration::from_millis(50));
        assert_eq!(read_all(&mut client), refusal(0x06, 0x09), "the set is refused with a notice and a NAK");
        // the receiver's bytes reach the client
        qp.to_client(b"hello");
        std::thread::sleep(std::time::Duration::from_millis(50));
        assert_eq!(read_all(&mut client), b"hello");
        // while the receiver's data is garbled, a poll is dropped
        client.write_all(&frame(0x0A, 0x04, &[])).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        let mut dropped: Vec<u8> = Vec::new();
        qp.service(false, 0, &mut |b| { dropped.extend_from_slice(b); Ok(()) });
        assert!(dropped.is_empty());
        drop(qp);
        assert!(std::fs::symlink_metadata(&link).is_err(), "the link goes when the port is dropped");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_refusal_is_a_notice_then_a_nak() {
        let r = refusal(0x06, 0x09);
        let mut p = UbxParser::new();
        let mut seen = Vec::new();
        for &c in &r {
            if !p.active() {
                if c == 0xB5 {
                    p.start();
                }
                continue;
            }
            if p.feed(c) {
                seen.push((p.cls, p.id, p.payload[..p.len].to_vec()));
            }
        }
        assert_eq!(seen.len(), 2);
        assert_eq!((seen[0].0, seen[0].1), (0x04, 0x02));
        assert_eq!(String::from_utf8_lossy(&seen[0].2), "gpsfeed query port: only polls are allowed (refused 06-09)");
        assert_eq!(seen[1], (0x05, 0x00, vec![0x06, 0x09]));
    }
}
