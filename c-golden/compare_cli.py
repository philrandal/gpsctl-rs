#!/usr/bin/env python3
"""Runs the real C gpsctl and the Rust gpsctl with the same command line, each against its own fresh fake receiver
(fake_any.py, answering polls with realistic bodies), and compares stdout, exit status and every frame the tool SET.
usage: compare_cli.py <c gpsctl> <rust gpsctl> [name-filter]    (needs /etc/gpsctl.conf = the shipped config, for the
configuration-driven commands; the Rust tool reads the same file)"""
import os, re, struct, subprocess, sys, time, signal

HERE = os.path.dirname(os.path.abspath(__file__))
C, RUST = sys.argv[1], sys.argv[2]
FILTER = sys.argv[3] if len(sys.argv) > 3 else ""

def u16(x): return struct.pack("<H", x)
def u32(x): return struct.pack("<I", x & 0xFFFFFFFF)
def i32(x): return struct.pack("<i", x)

def padded(s, n): return s.encode().ljust(n, b"\0")
monver = padded("ROM CORE 3.01 (107888)", 30) + padded("00080000", 10) + padded("FWVER=SPG 3.01", 30) + padded("PROTVER=18.00", 30) + padded("GPS;GLO;GAL;BDS", 30)

def pvt(valid=7, fix=3, flags=1, nano=-537, lat=515000000, lon=-12345678, hmsl=45678):
    b = u32(123456) + u16(2026) + bytes([11, 21, 13, 5, 5, valid]) + u32(30) + i32(nano) + bytes([fix, flags, 0, 14])
    b += i32(lon) + i32(lat) + i32(52000) + i32(hmsl) + u32(2500) + u32(3100)
    b += i32(10) + i32(20) + i32(30) + i32(500) + i32(1234567) + u32(100) + u32(250000) + u16(120)
    return (b + bytes(92 - len(b)))

def sat(gnss, sv, cno, el, az, res, flags): return bytes([gnss, sv, cno, el & 255]) + struct.pack("<hh", az, res) + u32(flags)
sats = u32(1) + bytes([1, 5, 0, 0]) + b"".join([
    sat(0, 5, 40, 60, 120, -15, 0x1 | 8 | 0x10 | (4 << 8) | (1 << 11) | (1 << 12)),
    sat(2, 11, 35, 30, 200, 7, 5 | 8 | 0x10 | (1 << 11) | (1 << 16)),
    sat(0, 9, 40, 10, 300, 3, 4 | 0x10 | (2 << 8) | (1 << 12)),
    sat(6, 3, 20, -5, 359, 3276, 2 | 0x20 | (5 << 8)),
    sat(3, 22, 28, 45, 90, 0, 7 | 8 | 0x10 | (1 << 11) | (1 << 6) | (1 << 7) | (1 << 17) | (1 << 20) | (1 << 21) | (1 << 22) | (1 << 13) | (1 << 14)),
])

gnss = bytes.fromhex("00202007" "00081000 01000101" "01010300 00000101" "02040800 01000101" "03081000 00000101" "04000800 00000103" "05000300 00000105" "06080e00 00000101")
nav5 = bytes.fromhex("ffff0202" "00000000" "01000000" "1400" "6400" "6400" "2800" "2800" "003c0814" "0000" "0000" "03" "0000000000")  # 36 bytes
tp5 = bytes.fromhex("0001000038001400" "40420f00" "40420f00" "00000000" "20a10700" "00000000" "77000000")
def timtp(qerr=-1681, flags=3): return u32(123456000) + u32(0) + i32(qerr) + u16(2400) + bytes([flags, 0x01])   # TIM-TP: towMS, towSubMS, qErr (ps), week, flags, refInfo
prt = bytes.fromhex("0100" "0000" "d0080000" "00c20100" "0700" "0300" "0000" "0000")
nmea = bytes.fromhex("00410000" "00000000" "00000100" "00000000" "00000000")
def monhw(noise=85, agc=4285, ast=2, apwr=1, jam=1, jind=0, flags_extra=0):   # MON-HW (60 bytes): noisePerMS, agcCnt, aStatus, aPower, flags (jammingState in bits 2-3), jamInd
    return bytes(16) + u16(noise) + u16(agc) + bytes([ast, apwr, (jam << 2) | flags_extra, 0]) + bytes(4) + bytes(17) + bytes([jind, 0, 0]) + bytes(12)
def navx5(min_cno=25):   # CFG-NAVX5 (40 bytes): version 2, minSVs 3, maxSVs 32, minCNO at offset 12, ackAiding at 17
    b = bytearray(40); b[0] = 2; b[10] = 3; b[11] = 32; b[12] = min_cno; b[17] = 1
    return bytes(b)
KEYS = {
    "0a04": monver, "0107": pvt(), "0135": sats, "0613": bytes.fromhex("1f000000"), "063e": gnss, "0624": nav5, "0623": navx5(), "0631": tp5,
    "0608": bytes.fromhex("e80301000100"), "0686": bytes.fromhex("00010a0005000000"), "0600": prt, "0617": nmea,
    "0601": bytes.fromhex("f0000001000101" "00"), "0609": b"\0", "0604": b"\0", "0d01": timtp(), "0a09": monhw(),
}

def mask_build(text):
    """--version also prints when, for what and with which compiler the binary was built; those lines differ between
    the C and the Rust build by nature, so only their presence is compared."""
    return re.sub(r"^(built|architecture|compiler) .*$", r"\1 @BUILD", text, flags=re.M)


CONF = "/etc/gpsctl.conf"
def with_conf_baud(env_extra):
    """CONF_BAUD=<text>: runs with "baud rate = <text>" added to [gpsctl] in /etc/gpsctl.conf (both programs read that file).
    Returns the original text to put back afterwards, or None."""
    if "CONF_BAUD" not in env_extra: return None
    orig = open(CONF).read()
    assert "\nbaud rate" not in orig, "the test config must not set baud rate itself"
    open(CONF, "w").write(orig.replace("[gpsctl]\n", "[gpsctl]\nbaud rate = " + env_extra["CONF_BAUD"] + "\n", 1))
    return orig

def run(tool, args, env_extra, keys, stateful, timeout=60):
    orig = with_conf_baud(env_extra)
    try:
        return run_one(tool, args, env_extra, keys, stateful, timeout)
    finally:
        if orig is not None: open(CONF, "w").write(orig)

def run_one(tool, args, env_extra, keys, stateful, timeout=60):
    log = f"/tmp/cmp_{os.getpid()}_{os.path.basename(tool)}.log"
    fake = subprocess.Popen([sys.executable, os.path.join(HERE, env_extra.get("FAKE_SCRIPT", "fake_any.py")), log] + [f"{k}={v.hex()}" for k, v in keys.items()],
                            stdout=subprocess.PIPE, text=True, env={**os.environ, **env_extra, "FAKE_STATEFUL": "1" if stateful else "0"})
    path = fake.stdout.readline().strip()
    try:
        t0 = time.time()
        r = subprocess.run([tool] + [path if a == "@PORT" else a for a in args], capture_output=True, text=True,
                           timeout=timeout, env={**os.environ, **env_extra})
        dt = time.time() - t0
        time.sleep(0.15)
        sets = open(log).read().replace(path, "@PORT") if os.path.exists(log) else ""
        return r.returncode, mask_build(r.stdout.replace(path, "@PORT")), r.stderr.replace(path, "@PORT"), sets, dt
    finally:
        fake.kill(); fake.wait()

P = ["-p", "@PORT", "--shared_port"] + (os.environ.get("EXTRA_ARGS", "").split() or [])
scen = []
def S(name, args, keys=None, stateful=False, env=None): scen.append((name, args, keys or KEYS, stateful, env or {}))
for q in ["fix", "version", "satellites", "config", "hardware"]:
    S(f"query {q}", P + ["-Q", q]); S(f"query {q} json", P + ["-Q", q, "-j"]); S(f"query {q} -vv", P + ["-Q", q, "-vv"])
S("fix not valid", P + ["-Q", "fix"], {**KEYS, "0107": pvt(valid=0, fix=0, flags=0, nano=0, lat=0, lon=0)})
S("fix 2d south west", P + ["-Q", "fix"], {**KEYS, "0107": pvt(fix=2, lat=-335000000, lon=-700000000, hmsl=-5000)})
S("fix 2d south west json", P + ["-Q", "fix", "-j"], {**KEYS, "0107": pvt(fix=2, lat=-335000000, lon=-700000000, hmsl=-5000)})
S("fix midnight borrow", P + ["-Q", "fix"], {**KEYS, "0107": pvt(nano=-900000000)})
S("no sats", P + ["-Q", "satellites"], {**KEYS, "0135": u32(1) + bytes([1, 0, 0, 0])})
S("short sat body", P + ["-Q", "satellites"], {**KEYS, "0135": b"\x01\x02\x03"})
S("config short anten", P + ["-Q", "config"], {**KEYS, "0613": b"\x01"})
S("config power/interval", P + ["-Q", "config"], {**KEYS, "0686": bytes.fromhex("0002 0a00 0500 0000".replace(" ", "")), "0631": tp5[:12] + bytes.fromhex("0a000000") + tp5[16:28] + bytes.fromhex("7f000000")})
S("config freq mode", P + ["-Q", "config", "-j"], {**KEYS, "0631": tp5[:28] + bytes.fromhex("5f000000")})
S("config freq mode text", P + ["-Q", "config"], {**KEYS, "0631": tp5[:28] + bytes.fromhex("5f000000")})
S("nmea yes", P + ["-n", "yes"]); S("nmea no", P + ["-n", "no", "-v"], stateful=True)
S("nmea on + version", P + ["-n", "on", "-Q", "version"], stateful=True)
S("nmea off already", P + ["-n", "n", "-Q", "version", "-vv"], {**KEYS, "0600": prt[:14] + b"\x01\x00" + prt[16:]})
S("save", P + ["--save_config"]); S("reset", P + ["--reset"]); S("satellites", P + ["--satellites"], stateful=True)
gnss_glo = gnss[:-8] + bytes.fromhex("06080e00 00000100")           # receiver has GLONASS off, the config says on
gnss_noGal = gnss[:4 + 8 * 2] + bytes.fromhex("02040800 00000101") + gnss[4 + 8 * 3:]  # receiver has Galileo off
gnss_same = gnss[:4+8*2]+bytes.fromhex("02040800 01000101")+gnss[4+8*3:]
S("sats unchanged", P + ["--satellites"], {**KEYS, "063e": gnss_same}, stateful=True)
S("sats glonass differs", P + ["--satellites"], {**KEYS, "063e": gnss_glo}, stateful=True)
S("sats galileo differs", P + ["--satellites"], {**KEYS, "063e": gnss_noGal}, stateful=True)
S("timing galileo differs", P + ["--configure_for_timing"], {**KEYS, "063e": gnss_noGal}, stateful=True)
S("sats galileo differs, silent after reset", P + ["--satellites"], {**KEYS, "063e": gnss_noGal}, stateful=True, env={"FAKE_SILENT_AFTER_RST": "1"})
S("sats galileo differs, save silent", P + ["--satellites"], {**KEYS, "063e": gnss_noGal, "0609": b"-"}, stateful=True)
S("sats short gnss", P + ["--satellites"], {**KEYS, "063e": gnss[:8]}, stateful=True)
S("timing", P + ["--configure_for_timing"], stateful=True)
S("order", P + ["--save_config", "-Q", "version", "--satellites", "-n", "yes"], stateful=True)
S("save silent", P + ["--save_config"], {**KEYS, "0609": b"-"})
FR = {**KEYS, "0609": bytes(13), "0a04": monver}
FB = ["-b", "115200"]
S("factory reset", P + FB + ["--factory_reset=yes"], FR, env={"FAKE_BAUD": "115200"})
S("factory reset then query", P + FB + ["--factory_reset=yes", "-Q", "version"], FR, env={"FAKE_BAUD": "115200"})
S("factory reset then nmea", P + FB + ["--factory_reset=yes", "-n", "no"], FR, stateful=True, env={"FAKE_BAUD": "115200"})
S("factory reset arg no", P + FB + ["--factory_reset=no"], FR)
S("factory reset arg YES", P + FB + ["--factory_reset=YES"], FR)
S("factory reset no arg", P + FB + ["--factory_reset"], FR)
S("factory reset space arg", P + FB + ["--factory_reset", "yes"], FR, env={"FAKE_BAUD": "115200"})
S("factory reset stays at old baud", P + FB + ["--factory_reset=yes"], FR, env={"FAKE_BAUD": "115200", "FAKE_NOSWITCH": "1"})
S("factory reset silent after restart", P + FB + ["--factory_reset=yes"], FR, env={"FAKE_BAUD": "115200", "FAKE_SILENT_AFTER_RST": "1"})
S("reset silent", P + ["--reset"], {**KEYS, "0604": b"-"})
S("timing silent tp5", P + ["--configure_for_timing"], {**KEYS, "0631": b"-"}, stateful=True)
S("timing silent nav5", P + ["--configure_for_timing"], {**KEYS, "0624": b"-"}, stateful=True)
S("satellites silent", P + ["--satellites"], {**KEYS, "063e": b"-"}, stateful=True)
S("nmea silent prt", P + ["-n", "no"], {**KEYS, "0600": b"-"})
S("sync ubx", P + ["-s"]); S("sync u", P + ["-s", "u"]); S("sync bad", P + ["-s", "x"]); S("sync=ubx", P + ["--sync=ubx", "-vv"])
for a in ("-s=nmea", "-s=u", "-s=asc", "-s=ubxx", "-s=ASCII", "-s=", "--sync=zz", "-aubxx", "--autobaud=n", "--autobaud=nme"):
    S("method " + a, P + [a, "-Q", "version"])
S("baud 9600 query", P + ["-b", "9600", "-Q", "version", "-vv"])
S("newbaud noop", P + ["-B", "115200", "-vv"]); S("newbaud 230400", P + ["-B", "230400", "-vv"], stateful=True)
S("autobaud ubx", P + ["-a", "-vv"]); S("autobaud nmea silent", P + ["-a", "nmea", "-M", "115200"])
S("autobaud confirmed", P + ["-a", "-v"], {**KEYS, "0600": prt[:8] + u32(921600) + prt[12:]})
S("autobaud confirmed -vv + nmea off", P + ["-a", "-vv", "-n", "no"], {**KEYS, "0600": prt[:8] + u32(921600) + prt[12:]}, stateful=True)
S("autobaud confirmed quiet", P + ["-q", "-a"], {**KEYS, "0600": prt[:8] + u32(921600) + prt[12:]})
S("autobaud unconfirmable", P + ["-a", "-vv"], {**KEYS, "0600": b"-"})
def at(b): return {**KEYS, "0600": prt[:8] + u32(b) + prt[12:]}
S("autobaud newbaud first hit", P + ["-a", "-vv", "-B", "115200"], at(115200), env={"FAKE_BAUD": "115200"})
S("autobaud newbaud first hit -v", P + ["-a", "-v", "-B", "115200"], at(115200), env={"FAKE_BAUD": "115200"})
S("autobaud newbaud probe quiet", P + ["-q", "-a", "-B", "115200"], at(115200), env={"FAKE_BAUD": "115200"})
S("autobaud newbaud outside range", P + ["-a", "-vv", "-B", "115200", "-X", "57600"], at(115200), env={"FAKE_BAUD": "115200"})
S("autobaud maxbaud", P + ["-a", "-vv", "-X", "115200"], at(57600), env={"FAKE_BAUD": "57600"})
S("autobaud min and max", P + ["-a", "-v", "-M", "57600", "-X", "115200"], at(57600), env={"FAKE_BAUD": "57600"})
S("autobaud max below receiver", P + ["-a", "-v", "-X", "57600"], at(115200), env={"FAKE_BAUD": "115200"})
S("autobaud min=max", P + ["-a", "-vv", "-M", "115200", "-X", "115200"], at(115200), env={"FAKE_BAUD": "115200"})
S("conf baud: autobaud probes it first", P + ["-a", "-vv"], at(115200), env={"FAKE_BAUD": "115200", "CONF_BAUD": "115200"})
S("conf baud: autobaud probes it first -v", P + ["-a", "-v"], at(115200), env={"FAKE_BAUD": "115200", "CONF_BAUD": "115200"})
S("conf baud: autobaud miss", P + ["-a", "-vv", "-X", "57600"], at(115200), env={"FAKE_BAUD": "115200", "CONF_BAUD": "115200"})
S("conf baud: -B overrides it for -a", P + ["-a", "-vv", "-B", "57600"], at(57600), env={"FAKE_BAUD": "57600", "CONF_BAUD": "115200"})
S("conf baud: configure moves the receiver", P + ["--configure_for_timing", "-vv"], stateful=True, env={"CONF_BAUD": "230400"})
S("conf baud: configure moves the receiver -v", P + ["--configure_for_timing", "-v"], stateful=True, env={"CONF_BAUD": "230400"})
S("conf baud: configure, already there", P + ["--configure_for_timing", "-vv"], stateful=True, env={"CONF_BAUD": "115200"})
S("conf baud: configure, -B wins", P + ["--configure_for_timing", "-B", "115200", "-vv"], stateful=True, env={"CONF_BAUD": "230400"})
S("conf baud: configure, -B moves, then config does not", P + ["-B", "230400", "--configure_for_timing", "-vv"], stateful=True, env={"CONF_BAUD": "230400"})
S("conf baud: 0 leaves it alone", P + ["--configure_for_timing", "-vv"], stateful=True, env={"CONF_BAUD": "0"})
S("conf baud: a query never moves it", P + ["-Q", "version", "-vv"], stateful=True, env={"CONF_BAUD": "230400"})
S("conf baud: satellites never move it", P + ["--satellites", "-vv"], stateful=True, env={"CONF_BAUD": "230400"})
S("conf baud: check never moves it", P + ["--check_timing"], stateful=True, env={"CONF_BAUD": "230400"})
S("conf baud: not a rate", P + ["-Q", "version"], env={"CONF_BAUD": "1234"})
S("conf baud: not a number", P + ["-Q", "version"], env={"CONF_BAUD": "fast"})
S("conf baud: negative", P + ["-Q", "version"], env={"CONF_BAUD": "-9600"})
S("conf baud: not a rate, autobaud", P + ["-a", "-vv"], at(115200), env={"FAKE_BAUD": "115200", "CONF_BAUD": "1234"})
S("conf baud: configure silent receiver", P + ["--configure_for_timing"], {**KEYS, "0600": b"-"}, stateful=True, env={"CONF_BAUD": "230400"})
S("autobaud newbaud nmea sync", P + ["-a", "nmea", "-v", "-B", "115200", "-X", "230400", "-M", "115200"])
S("maxbaud no auto", P + ["-X", "115200"]); S("maxbaud bad", P + ["-a", "-X", "1234"]); S("maxbaud text", P + ["-a", "-X", "abc"])
S("min above max", P + ["-a", "-M", "115200", "-X", "9600"]); S("min above max long", P + ["-a", "--minbaud=921600", "--maxbaud=460800"])
S("min above default max", P + ["-a", "-M", "921600", "-v"], at(921600), env={"FAKE_BAUD": "921600"})
S("maxbaud repeated", P + ["-a", "-X", "9600", "-X", "9600"])
S("echo 1", P + ["-e1"]); S("echo=1 vv", P + ["--echo=1", "-vv"])
S("quiet query", P + ["-q", "-Q", "version"])
S("silent receiver", P + ["-Q", "version"], {**KEYS, "0a04": b"-"})
S("silent receiver vv", P + ["-Q", "version", "-vv"], {**KEYS, "0a04": b"-"})
S("fix time pulse gnss", P + ["-Q", "fix"], {**KEYS, "0d01": timtp(qerr=2500, flags=0)})
S("fix time pulse utc not available", P + ["-Q", "fix"], {**KEYS, "0d01": timtp(qerr=0, flags=1)})
S("fix time pulse json", P + ["-Q", "fix", "-j"]); S("fix time pulse json gnss", P + ["-Q", "fix", "-j"], {**KEYS, "0d01": timtp(qerr=-42000, flags=2)})
S("fix time pulse -vv", P + ["-Q", "fix", "-vv"])
S("fix no time pulse -vv", P + ["-Q", "fix", "-vv"], {**KEYS, "0d01": b"-"}); S("fix no time pulse json", P + ["-Q", "fix", "-j"], {**KEYS, "0d01": b"-"})
S("fix short time pulse", P + ["-Q", "fix"], {**KEYS, "0d01": b"\0" * 8})
def msgrate(i, on): return bytes([0xF0, i, 0, 1 if on else 0, 0, 1, 1, 0])      # CFG-MSG body: UART1 is the second rate
NK = {**KEYS, **{"0601f0%02x" % i: msgrate(i, i in (4, 8)) for i in range(9)}}       # RMC (4) and ZDA (8) on, as in the shipped config
def pvt_tacc(tacc, **kw): b = pvt(**kw); return b[:12] + u32(tacc) + b[16:]
S("check timing (nmea differs)", P + ["--check_timing"])
S("check timing all pass", P + ["--check_timing"], NK)
S("check timing all pass -q", P + ["-q", "--check_timing"], NK)
S("check timing after configuring", P + ["--configure_for_timing", "--check_timing"], NK, stateful=True)
S("check timing nav differs", P + ["--check_timing"], {**NK, "0624": bytes.fromhex("ffff0403" "00000000" "01000000" "0a00" "c800" "6400" "3200" "2800" "003c0814" "0000" "0000" "06" "0000000000")})
S("check timing nav differs a little", P + ["--check_timing"], {**NK, "0624": bytes.fromhex("ffff0302" "00000000" "01000000" "1400" "6400" "6400" "2800" "2800" "003c0814" "0000" "0000" "03" "0000000000")})
S("check timing pulse differs", P + ["--check_timing"], {**NK, "0631": bytes.fromhex("0001000040000800" "80841e00" "40420f00" "00000000" "20a10700" "ffffffff" "5f000000")})
S("check timing pulse grid gps", P + ["--check_timing"], {**NK, "0631": tp5[:28] + bytes.fromhex("77010000")})
S("check timing no fix", P + ["--check_timing"], {**NK, "0107": pvt(valid=0, fix=0, flags=0, nano=0, lat=0, lon=0)})
S("check timing date not valid", P + ["--check_timing"], {**NK, "0107": pvt(valid=2)})
S("check timing time not resolved", P + ["--check_timing"], {**NK, "0107": pvt(valid=3)})
S("check timing accuracy high", P + ["--check_timing"], {**NK, "0107": pvt_tacc(5000)})
S("check timing accuracy at the limit", P + ["--check_timing"], {**NK, "0107": pvt_tacc(1000)})
S("check timing pulse gnss base", P + ["--check_timing"], {**NK, "0d01": timtp(qerr=2500, flags=0)})
S("check timing pulse no utc", P + ["--check_timing"], {**NK, "0d01": timtp(qerr=-42000, flags=1)})
S("check timing no tim-tp", P + ["--check_timing"], {**NK, "0d01": b"-"})
S("check timing no nav-pvt", P + ["--check_timing"], {**NK, "0107": b"-"})
S("check timing no cfg-nav5", P + ["--check_timing"], {**NK, "0624": b"-"})
S("check timing then save", P + ["--check_timing", "--save_config"], NK)
S("check timing twice", P + ["--check_timing", "--check_timing"], NK)
S("check timing antenna short", P + ["--check_timing"], {**NK, "0a09": monhw(ast=3)})
S("check timing antenna open, power off", P + ["--check_timing"], {**NK, "0a09": monhw(ast=4, apwr=0)})
S("check timing jamming warning", P + ["--check_timing"], {**NK, "0a09": monhw(jam=2, jind=90)})
S("check timing jamming critical and no fix", P + ["--check_timing"], {**NK, "0a09": monhw(jam=3), "0107": pvt(valid=0, fix=0, flags=0, nano=0, lat=0, lon=0)})
S("check timing no supervisor, monitor off", P + ["--check_timing"], {**NK, "0a09": monhw(ast=1, apwr=2, jam=0, agc=0)})
S("check timing undefined hardware codes", P + ["--check_timing"], {**NK, "0a09": monhw(ast=9, apwr=9, jam=0)})
S("check timing no mon-hw", P + ["--check_timing"], {**NK, "0a09": b"-"})
S("check timing no mon-hw -vv", P + ["--check_timing", "-vv"], {**NK, "0a09": b"-"})
S("check timing short mon-hw -vv", P + ["--check_timing", "-vv"], {**NK, "0a09": monhw()[:40]})
S("check timing no mon-hw and no nav-pvt", P + ["--check_timing"], {**NK, "0a09": b"-", "0107": b"-"})
S("hardware antenna short", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw(ast=3, apwr=0)})
S("hardware antenna open json", P + ["-Q", "hardware", "-j"], {**KEYS, "0a09": monhw(ast=4, apwr=0)})
S("hardware antenna initializing", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw(ast=0, apwr=2)})
S("hardware no supervisor, monitor off", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw(ast=1, apwr=2, jam=0, agc=0)})
S("hardware jamming warning", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw(jam=2, jind=120, noise=4000, agc=8191)})
S("hardware jamming critical json", P + ["-Q", "hardware", "-j"], {**KEYS, "0a09": monhw(jam=3, jind=255, noise=65535, agc=8191)})
S("hardware other flag bits", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw(jam=1, flags_extra=0x13)})
S("hardware undefined codes", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw(ast=9, apwr=9, jam=0, agc=1)})
S("hardware undefined codes json", P + ["-Q", "hardware", "-j"], {**KEYS, "0a09": monhw(ast=200, apwr=200)})
S("hardware agc rounding", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw(agc=4095)})
S("hardware longer body", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw() + bytes(8)})
S("hardware short body", P + ["-Q", "hardware"], {**KEYS, "0a09": monhw()[:59]})
S("hardware silent", P + ["-Q", "hardware"], {**KEYS, "0a09": b"-"})
S("hardware silent -vv", P + ["-Q", "hardware", "-vv"], {**KEYS, "0a09": b"-"})
S("hardware silent -v json", P + ["-Q", "hardware", "-v", "-j"], {**KEYS, "0a09": b"-"})
S("config min cno 6 json", P + ["-Q", "config", "-j"], {**KEYS, "0623": navx5(6)})
S("config no navx5", P + ["-Q", "config"], {**KEYS, "0623": b"-"})
S("config no navx5 json", P + ["-Q", "config", "-j"], {**KEYS, "0623": b"-"})
S("config no navx5 -vv", P + ["-Q", "config", "-vv"], {**KEYS, "0623": b"-"})
S("config short navx5", P + ["-Q", "config"], {**KEYS, "0623": navx5()[:39]})
S("check timing min cno differs", P + ["--check_timing"], {**NK, "0623": navx5(6)})
S("check timing min cno zero", P + ["--check_timing"], {**NK, "0623": navx5(0)})
S("check timing no cfg-navx5", P + ["--check_timing"], {**NK, "0623": b"-"})
S("check timing no cfg-navx5 -vv", P + ["--check_timing", "-vv"], {**NK, "0623": b"-"})
S("check timing short cfg-navx5", P + ["--check_timing"], {**NK, "0623": navx5()[:39]})
S("check timing nav and min cno differ", P + ["--check_timing"], {**NK, "0624": bytes.fromhex("ffff0302" "00000000" "01000000" "1400" "6400" "6400" "2800" "2800" "003c0814" "0000" "0000" "03" "0000000000"), "0623": navx5(10)})
gnss_wrong = gnss.replace(bytes.fromhex("01010300 00000101"), bytes.fromhex("01010300 01000101")).replace(bytes.fromhex("02040800 01000101"), bytes.fromhex("02040600 01000101"))   # SBAS on, Galileo at most 6 channels
S("check timing satellites differ", P + ["--check_timing"], {**NK, "063e": gnss_wrong})
S("timing min cno from receiver at 6", P + ["--configure_for_timing"], {**KEYS, "0623": navx5(6)}, stateful=True)
S("timing silent navx5", P + ["--configure_for_timing"], {**KEYS, "0623": b"-"}, stateful=True)
S("timing short navx5", P + ["--configure_for_timing"], {**KEYS, "0623": navx5()[:39]}, stateful=True)
S("timing longer navx5", P + ["--configure_for_timing"], {**KEYS, "0623": navx5(6) + bytes(4)}, stateful=True)
S("silent fix", P + ["-Q", "fix"], {**KEYS, "0107": b"-"}); S("silent version", P + ["-Q", "version"], {**KEYS, "0a04": b"-"}); S("silent sats", P + ["-Q", "satellites"], {**KEYS, "0135": b"-"})
S("silent cfg", P + ["-Q", "config", "-vv"], {**KEYS, "0613": b"-"})
S("bad baud", P + ["-b", "1234"]); S("bad baud text", P + ["-b", "abc"]); S("big baud", P + ["-b", "99999999999"])
S("bad query", P + ["-Q", "bogus"]); S("unknown short", P + ["-x"]); S("unknown long", P + ["--bogus"])
S("sync+autobaud", P + ["-s", "-a"]); S("json no query", P + ["-j"]); S("minbaud no auto", P + ["-M", "9600"])
S("quiet+verbose", P + ["-q", "-v"]); S("missing arg", P + ["-b"]); S("missing arg long", P + ["--port"])
S("too many v", P + ["-vvv"]); S("long with arg on flag", P + ["--quiet=5"]); S("long junk suffix", P + ["--portx"])
S("nmea missing", P + ["-n"]); S("echo not int", P + ["-eabc"]); S("query attached", P + ["-Qversion"]); S("cluster", P + ["-vjQ", "version"])
S("repeat option", P + ["-b", "9600", "-b", "9600"]); S("repeat json", P + ["-Q", "fix", "-j", "-j", "-j", "-j"])
S("double dash", P + ["--", "-Q", "version"]); S("non-option args", P + ["foo", "-Q", "version", "bar"])
S("extra word", P + ["foo"]); S("echo with space", P + ["-e", "1"]); S("words after dash dash", P + ["foo", "--", "bar"])
S("extra word with query", P + ["-Q", "version", "foo"], ); S("extra word vv", P + ["-vv", "-Q", "version", "foo"])
S("extra word and conflict", P + ["foo", "-q", "-v"]); S("version with extra", P + ["-V", "foo"]); S("version short", ["-V"]); S("version long", ["--version"]); S("help with extra", P + ["--help", "foo"])
m9ver = padded("EXT CORE 4.04 (7f89f7)", 30) + padded("00190000", 10) + padded("FWVER=SPG 4.04", 30) + padded("PROTVER=32.00", 30) + padded("GPS;GLO;GAL;BDS", 30)
nover = padded("ROM CORE 3.01 (107888)", 30) + padded("00080000", 10) + padded("FWVER=SPG 3.01", 30)
M9 = {**KEYS, "0a04": m9ver}
S("m9 version", P + ["-Q", "version"], M9); S("m9 version json", P + ["-j", "-Q", "version"], M9); S("m9 version vv", P + ["-vv", "-Q", "version"], M9)
S("m9 satellites", P + ["--satellites"], M9); S("m9 timing", P + ["--configure_for_timing"], M9)
S("m9 timing then version", P + ["--configure_for_timing", "-Q", "version"], M9)
S("no protver satellites", P + ["--satellites"], {**KEYS, "0a04": nover}); S("no protver version", P + ["-Q", "version"], {**KEYS, "0a04": nover})
S("silent monver satellites", P + ["--satellites"], {**KEYS, "0a04": b"-"})
S("negative echo", P + ["--echo=-1"]); S("negative echo vv", P + ["-vv", "--echo=-1"]); S("negative echo short", P + ["-e=-5"])
S("not a terminal", ["-p", "/dev/null"]); S("no such port", ["-p", "/dev/nonexistent"])

fails = 0; n = 0
for name, args, keys, stateful, env in scen:
    if FILTER and FILTER not in name: continue
    n += 1
    a = run(C, args, env, keys, stateful)
    b = run(RUST, args, env, keys, stateful)
    same = a[:4] == b[:4]
    if os.environ.get("SHOW_STDERR") and a[2]: print("  C stderr:", repr(a[2]))
    if os.environ.get("SHOW"): print("  C stdout:", a[1].replace("\n", "\n    "), "\n  C sets:", [x[:24] for x in a[3].split("\n") if x], "\n  C stderr:", repr(a[2]))
    print(("ok   " if same else "DIFF ") + name + f"   (exit {a[0]}/{b[0]}, {a[4]:.1f}s/{b[4]:.1f}s)", flush=True)
    if not same:
        fails += 1
        for label, i in (("stdout", 1), ("sets", 3)):
            if a[i] != b[i]:
                print(f"  --- C {label}:\n{a[i]}  --- Rust {label}:\n{b[i]}")
        if a[0] != b[0]: print(f"  exit: C {a[0]}, Rust {b[0]}")
        if a[2] != b[2]: print(f"  stderr: C {a[2]!r}, Rust {b[2]!r}")
print(f"\n{n - fails} of {n} identical")
sys.exit(1 if fails else 0)
