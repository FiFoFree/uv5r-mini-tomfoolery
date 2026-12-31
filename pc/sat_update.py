#!/usr/bin/env python3
"""Set MINI SAT's clock to the PC's and send it today's orbits (MINI SAT, or SAT PLUS 2.0 and later, open on the radio).

    py -m pip install pyserial
    py sat_update.py --port COM5              clock, orbits, then the passes it finds
    py sat_update.py --port COM5 --clock      the clock only (no internet needed)
    py sat_update.py --port COM5 --marks      print what was marked

Close the Open-UV5R web page first, so the port is free. Orbits come from CelesTrak; every few weeks is enough for
Transit, LES-1 and AO-7, every few days for the ISS.
"""
import argparse
import datetime
import sys
import time
import urllib.request

SATS = {965: 'Transit', 1002: 'LES-1', 7530: 'AO-7', 25544: 'ISS', 27607: 'SO-50', 61781: 'AO-123', 43678: 'PO-101'}
URL = 'https://celestrak.org/NORAD/elements/gp.php?CATNR=%d&FORMAT=TLE'


def ask(ser, command, timeout=3.0):
    """Send one command. Its '@' lines and whether it was taken. Bit 7 of each byte is cleared: some cables flip it."""
    ser.reset_input_buffer()
    ser.write(b'\r\n!' + command.encode('ascii') + b'\r\n')
    buf, out, end = b'', [], time.time() + timeout
    while time.time() < end:
        buf += bytes(x & 0x7F for x in ser.read(512))
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            t = raw.decode('ascii', 'replace').strip()
            if t == '@ok':
                return out, True
            if t.startswith('@err'):
                return out + [t], False
            if t.startswith('@'):
                out.append(t)
    return out, False


def sure(ser, command, tries=4):
    for _ in range(tries):
        out, ok = ask(ser, command)
        if ok:
            return out
    return None


def set_clock(ser):
    for _ in range(4):
        n = datetime.datetime.now(datetime.timezone.utc)
        t = n.replace(microsecond=0) + datetime.timedelta(seconds=1)
        time.sleep(max(0, (t - n).total_seconds() - 0.02))
        if ask(ser, 'app utc ' + t.strftime('%Y%m%d%H%M%S'))[1]:
            print('Clock set: %s' % t.astimezone().strftime('%Y-%m-%d %H:%M:%S'))
            return True
    return False


def orbit(num):
    req = urllib.request.Request(URL % num, headers={'User-Agent': 'satplus-update/1.0'})
    with urllib.request.urlopen(req, timeout=20) as r:
        lines = [l.rstrip() for l in r.read().decode('ascii', 'replace').splitlines()]
    a = [l for l in lines if l.startswith('1 ') and len(l) >= 69]
    b = [l for l in lines if l.startswith('2 ') and len(l) >= 69]
    if not a or not b:
        raise ValueError('no orbit in the answer: %s' % ' '.join(lines)[:60])
    return a[0][:69], b[0][:69]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--port', required=True, help="the cable's port, e.g. COM5")
    p.add_argument('--clock', action='store_true', help='set the clock only')
    p.add_argument('--marks', action='store_true', help='print the marks only')
    a = p.parse_args()
    try:
        import serial
    except ImportError:
        sys.exit('pyserial is missing: py -m pip install pyserial')
    try:
        ser = serial.serial_for_url(a.port, 115200, timeout=0.05)
    except Exception as e:
        sys.exit('Cannot open %s: %s\n(Close the web page and other programs that use it.)' % (a.port, e))
    try:
        if a.marks:
            got = sure(ser, 'app marks')
            if got is None:
                sys.exit('No answer. Is MINI SAT open on the radio?')
            print('\n'.join(l[6:] for l in got if l.startswith('@mark')) or 'Nothing marked.')
            return
        if not set_clock(ser):
            sys.exit('No answer. Is MINI SAT open on the radio?')
        if a.clock:
            return
        for num, name in SATS.items():
            try:
                one, two = orbit(num)
            except Exception as e:
                print('%-8s not updated: %s' % (name, e))
                continue
            good = False
            for _ in range(4):                         # the second line belongs to the first: both again if one is lost
                if ask(ser, 'app tle1 ' + one)[1] and ask(ser, 'app tle2 ' + two)[1]:
                    good = True
                    break
            print('%-8s %s' % (name, 'orbit of day ' + one[18:26] if good else 'the radio did not take it'))
        print('Working out the passes...')
        time.sleep(20)
        for l in sure(ser, 'app passes') or []:
            if l.startswith('@pass'):
                print('  ' + l[6:])
    finally:
        ser.close()


if __name__ == '__main__':
    main()
