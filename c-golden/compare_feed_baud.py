#!/usr/bin/env python3
"""gpsfeed's baud handling: the C and the Rust gpsfeed must say the same about a bad -B and about bad configuration
values (their first lines of output and exit status; a good run is cut off after 2 s).
usage: compare_feed_baud.py <c gpsfeed> <rust gpsfeed>"""
import subprocess, sys, tempfile, os

C, RUST = sys.argv[1], sys.argv[2]
CONFS = {
    "good": "[gpsctl]\nport = /dev/null\nbaud rate = 57600\n[gpsfeed]\nquery port =\n",
    "baud text": "[gpsctl]\nport = /dev/null\nbaud rate = 115200x\n[gpsfeed]\nquery port =\n",
    "baud nonstandard": "[gpsctl]\nport = /dev/null\nbaud rate = 12345\n[gpsfeed]\nquery port =\n",
    "autobaud bad": "[gpsctl]\nport = /dev/null\nautobaud minimum = 1234\nautobaud maximum = abc\n[gpsfeed]\nquery port =\n",
    "autobaud inverted": "[gpsctl]\nport = /dev/null\nautobaud minimum = 921600\nautobaud maximum = 9600\n[gpsfeed]\nquery port =\n",
}

def run(binary, args):
    try:
        r = subprocess.run([binary, *args], capture_output=True, text=True, timeout=2)
        return r.stderr.splitlines()[:3], r.returncode
    except subprocess.TimeoutExpired as e:
        err = (e.stderr or b"").decode() if isinstance(e.stderr, bytes) else (e.stderr or "")
        return err.splitlines()[:3], "running"

bad = total = 0
with tempfile.TemporaryDirectory() as d:
    sock = os.path.join(d, "s.sock")
    cases = [([ "-B", b, "-c", "/dev/null", "-s", sock]) for b in ["abc", "57600x", "12345", "0", "-5", "57600", "", " 9600", "+9600", "99999999999"]]
    for name, text in CONFS.items():
        p = os.path.join(d, name.replace(" ", "_") + ".conf")
        open(p, "w").write(text)
        cases += [["-c", p, "-s", sock], ["-a", "-c", p, "-s", sock]]
    for args in cases:
        total += 1
        c, r = run(C, args), run(RUST, args)
        # the cannot-open lines name the OS error in their own words; compare the lines before them
        strip = lambda x: ([l for l in x[0] if "cannot open" not in l], x[1])
        if strip(c) != strip(r):
            bad += 1
            print(f"DIFFERENT {args}:\n C: {c}\n R: {r}")
print(f"{total - bad}/{total} identical")
sys.exit(1 if bad else 0)
