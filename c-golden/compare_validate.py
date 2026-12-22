#!/usr/bin/env python3
"""Runs the C gpsctl and the Rust gpsctl with --validate on the same configuration files (the shipped ones and a set of
broken ones made here) and checks that stdout and the exit status are identical.
usage: compare_validate.py <c gpsctl> <rust gpsctl> [<c gpsfeed> <rust gpsfeed>]   (with the gpsfeed pair, gpsfeed --validate too)"""
import glob, os, subprocess, sys, tempfile

C, RUST = sys.argv[1], sys.argv[2]
FEEDS = sys.argv[3:5] if len(sys.argv) >= 5 else None
HERE = os.path.dirname(os.path.abspath(__file__))
SHIPPED = sorted(glob.glob(os.path.join(HERE, "..", "etc", "gpsctl.conf*")))

BASE = open(os.path.join(HERE, "..", "etc", "gpsctl.conf")).read()

def swap(old, new, text=BASE):
    assert old in text, old
    return text.replace(old, new, 1)

CASES = {
    "empty": "",
    "comments only": "; nothing here\n# or here\n",
    "typo section": swap("[Galileo]", "[Galilei]"),
    "typo key": swap("minimum channels=4", "minimun channels=4"),
    "wrong section": swap("[Time Pulse]", "[Time Pulse]\nEnabled = yes"),
    "duplicate": swap("[Time Pulse]", "[Time Pulse]\nRF group delay = 21"),
    "duplicate triple": BASE + "\n[gpsctl]\nverbosity = 1\nverbosity = 2\n",
    "entry before section": "top = 1\n" + BASE,
    "bad bool": swap("enabled = true", "enabled = maybe"),
    "bad int": swap("Antenna cable delay = 15 ; nanoseconds", "Antenna cable delay = 56 nanoseconds"),
    "range": swap("Minimum elevation =            20", "Minimum elevation =            200"),
    "bad double": swap("Position DoP mask =            10.0", "Position DoP mask =            0.5"),
    "bad name": swap("Dynamic model =                Stationary", "Dynamic model =                Statonary"),
    "bad baud": swap("baud rate = 115200", "baud rate = 115201"),
    "baud range": swap("autobaud minimum = 9600", "autobaud minimum = 921600\nautobaud maximum = 9600"),
    "channels": swap("maximum channels=16", "maximum channels=4"),
    "nothing enabled": swap("enabled = yes", "enabled = no").replace("enabled = yes", "enabled = no"),
    "beidou and glonass": BASE.replace("[Beidou]\nenabled = no", "[Beidou]\nenabled = yes"),
    "pulse": swap("Locked pulse length = 500000", "Locked pulse length = 2000000"),
    "feed nmea off": swap("RMC = on", "RMC = off").replace("source = ubx", "source = nmea"),
    "feed nmea default": swap("RMC = on", "RMC = off").replace("source = ubx\n", ""),
    "feed bad source": swap("source = ubx", "source = gpsd"),
    "query port same": swap("query port = /run/gpsfeed.tty", "query port = /var/run/chrony.clk.ttyAMA0.sock"),
    "relative paths": swap("port = /dev/ttyAMA0", "port = ttyAMA0").replace("socket = /var/run", "socket = var/run"),
    "no sections": "x = 1\ny = 2\n",
    "all nmea off": BASE.replace("RMC = on", "RMC = off").replace("ZDA = on", "ZDA = off").replace("source = ubx", "source = ubx"),
    "old nmea version": swap("version = 4.1", "version = 2.3"),
    "quoted": swap("sync method = ubx", 'sync method = "ubx"'),
    "name typo sync": swap("sync method = ubx", "sync method = ubbx"),
    "name typo dynamic model": swap("Stationary", "Statonary"),
    "name typo fix mode": swap("3D only", "3d onyl"),
    "name typo utc": swap("UTC standard =                 USNO", "UTC standard =                 USNOO"),
    "name typo source": swap("source = ubx", "source = ubxx"),
    "name far off": swap("sync method = ubx", "sync method = zzzzzz"),
    "name case and spaces": swap("sync method = ubx", "sync method =   UBX  "),
    "name number bad": swap("sync method = ubx", "sync method = 7"),
    "latin-1 comment": swap("[GPS]", "# caf\udce9\n[GPS]"),
    "unknown only": "[nothing like]\nx = 1\n[gpsctl]\nverbosity = 0\n",
    "misspelt section, no real one": "[gps ctl]\nport = /dev/ttyAMA0\n",
    "misspelt section after real one": "[gpsctl]\nverbosity = 0\n[gps ctl]\nport = /dev/ttyAMA0\n",
    "misspelt section before real one": "[gps ctl]\nport = /dev/ttyAMA0\n[gpsctl]\nverbosity = 0\n",
    "comment after section": swap("[GPS]", "[GPS] ; satellites"),
    "two bad lines": "garbage\n" + BASE + "\nmore garbage\n",
    "no name before =": swap("[GPS]", "= 3\n[GPS]"),
    "continued line": swap("sync method = ubx", "sync method = \\\nubx"),
    "continued bad line": "[gpsctl]\nabc \\\ndef\n",
    "unlike name, entries of one section": "[gps control]\nport = /dev/ttyAMA0\nsync method = ubx\nverbosity = 0\n",
    "unlike name, shared entries": "[zzzzzzzzzzzz]\nenabled = yes\n",
    "unlike name, mostly unknown": "[zzzzzzzzzzzz]\nport = x\na = 1\nb = 2\n",
    "unlike name beside real one": "[gpsctl]\nverbosity = 0\n[control things]\nsync method = ubx\n",
    "line too long": BASE + "\n; " + "x" * 2000 + "\n",
}

def run(binary, path, *extra):
    r = subprocess.run([binary, f"--validate={path}", *extra], capture_output=True, text=True)
    return r.stdout, r.returncode

bad = 0
total = 0
with tempfile.TemporaryDirectory() as d:
    files = [(os.path.basename(p), p) for p in SHIPPED]
    for name, text in CASES.items():
        p = os.path.join(d, name.replace(" ", "_") + ".conf")
        open(p, "w", errors="surrogateescape").write(text)
        files.append((name, p))
    for name, p in files:
        c, r = run(C, p), run(RUST, p)
        if FEEDS:
            fc = subprocess.run([FEEDS[0], "--validate", "-c", p], capture_output=True, text=True)
            fr = subprocess.run([FEEDS[1], "--validate", "-c", p], capture_output=True, text=True)
            total += 1
            if (fc.stdout, fc.returncode) != (fr.stdout, fr.returncode):
                bad += 1
                print(f"DIFFERENT (gpsfeed): {name}\n--- C ---\n{fc.stdout}exit {fc.returncode}\n--- Rust ---\n{fr.stdout}exit {fr.returncode}")
        total += 1
        if c != r:
            bad += 1
            print(f"DIFFERENT: {name}\n--- C ---\n{c[0]}exit {c[1]}\n--- Rust ---\n{r[0]}exit {r[1]}")
    # a directory in place of a file
    for extra in (["--validate=/tmp"], ):
        c, r = subprocess.run([C, *extra], capture_output=True, text=True), subprocess.run([RUST, *extra], capture_output=True, text=True)
        if (c.stdout, c.returncode) != (r.stdout, r.returncode):
            bad += 1
            print(f"DIFFERENT {extra}:\n C: {c.stdout!r}\n R: {r.stdout!r}")
    total += 1
    for extra in ([], ["-Q", "fix"], ["-v"], ["--check_timing"]):
        c = subprocess.run([C, "--validate=/nonexistent", *extra], capture_output=True, text=True)
        r = subprocess.run([RUST, "--validate=/nonexistent", *extra], capture_output=True, text=True)
        if (c.stdout, c.returncode) != (r.stdout, r.returncode):
            bad += 1
            print(f"DIFFERENT with {extra}:\n C: {c.stdout!r} {c.stderr!r} {c.returncode}\n R: {r.stdout!r} {r.stderr!r} {r.returncode}")
# how the file is chosen (-c, $GPSCTL_CONF, --validate=<file>), and what a file that can't be read does to a real run
with tempfile.TemporaryDirectory() as d:
    one, two, broken = (os.path.join(d, n) for n in ("one.conf", "two.conf", "broken.conf"))
    open(one, "w").write(BASE)
    open(two, "w").write("[gpsctl]\nverbosity = 0\n")
    open(broken, "w").write("[gpsctl] ; x\njunk\n")
    COMMON = [(["--validate", "-c", one], None), (["--validate", f"--config={one}"], None), (["--validate"], one),
              ([f"--validate={two}"], one), (["--validate", "-c", two], one), ([f"--validate={one}", "-c", one], None),
              ([f"--validate={one}", "-c", two], None), ([f"--validate={two}"], broken), (["--validate"], broken)]
    CTL = [(["-Q", "fix"], broken), (["-c", broken, "-Q", "fix"], None), (["-c", "/nonexistent", "-Q", "fix"], None),
           (["-c", one, "-p", "/dev/null", "--configure_for_timing"], None), (["-p", "/dev/null", "--configure_for_timing"], None)]
    FEED = [([], broken), (["-c", broken], None)]
    pairs = [((C, RUST), COMMON + CTL)] + ([((FEEDS[0], FEEDS[1]), COMMON + FEED)] if FEEDS else [])
    for (cbin, rbin), cases in pairs:
        for args, env in cases:
            e = dict(os.environ, **({"GPSCTL_CONF": env} if env else {}))
            c = subprocess.run([cbin, *args], capture_output=True, text=True, env=e, timeout=30)
            r = subprocess.run([rbin, *args], capture_output=True, text=True, env=e, timeout=30)
            total += 1
            # (stderr too, except while validating: there the C library adds its own complaints about an unreadable file)
            errs = not any(a.startswith("--validate") for a in args) or not c.stdout
            if (c.stdout, c.returncode) != (r.stdout, r.returncode) or (errs and c.stderr != r.stderr):
                bad += 1
                print(f"DIFFERENT {os.path.basename(cbin)} {args} GPSCTL_CONF={env}:\n C: {c.stdout!r} {c.stderr!r} {c.returncode}\n R: {r.stdout!r} {r.stderr!r} {r.returncode}")
if FEEDS:
    for extra in (["-v"], ["-a"], ["-B", "9600"], ["-s", "/x"]):
        fc = subprocess.run([FEEDS[0], "--validate", *extra], capture_output=True, text=True)
        fr = subprocess.run([FEEDS[1], "--validate", *extra], capture_output=True, text=True)
        total += 1
        if (fc.stdout, fc.stderr, fc.returncode) != (fr.stdout, fr.stderr, fr.returncode):
            bad += 1
            print(f"DIFFERENT gpsfeed --validate {extra}:\n C: {fc.stderr!r} {fc.returncode}\n R: {fr.stderr!r} {fr.returncode}")
total += 4
print(f"{total - bad}/{total} identical" if bad else f"all {total} identical")
sys.exit(1 if bad else 0)
