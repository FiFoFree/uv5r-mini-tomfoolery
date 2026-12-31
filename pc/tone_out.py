#!/usr/bin/env python3
"""Set the clock of the TONE OUT app, fetch what it has heard, and name the departments.

    py tone_out.py --port COM5                      sets the app's clock, shows and saves everything
    py tone_out.py --port COM5 --name 3 "NORTH FIRE"
    py tone_out.py --port COM5 --alert 3 on         (or off)

TONE OUT must be open on the radio. Stop radiomon.py first (Ctrl+C) and close the web page, so the port is free.
It writes tone_out_<date>_<time>.csv (every page and its tones, then the log, then the last single tones). Names have at most 14
characters. Every line carries a checksum, and a name or an alert is read back.
"""
import argparse
import csv
import datetime
import re
import sys
import time


def fetch(ser, command, timeout=4.0):
    """One monitor command: (its '@' lines, ended with @ok)."""
    ser.reset_input_buffer()
    ser.write(b'\r\n!' + command.encode('ascii') + b'\r\n')
    buf, out, end = b'', [], time.time() + timeout
    while time.time() < end:
        b = ser.read(512)
        if b:
            buf += bytes(x & 0x7F for x in b)
            end = max(end, time.time() + 1.0)
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            t = raw.decode('ascii', 'replace').rstrip('\r')
            if t == '@ok':
                return out, True
            if t.startswith('@err'):
                return out + [t], False
            if t.startswith('@'):
                out.append(t)
    return out, False


def checked(line):
    """The line without its checksum, or None if it doesn't fit."""
    body, sep, sum_ = line.rpartition(' *')
    x = 0
    for c in body:
        x ^= ord(c)
    return body if sep and sum_ == '%02X' % x else None


def ask(ser, command, whole=lambda g: len(g) == 1 and g[0].startswith('@tone ')):
    got = []
    for _ in range(6):
        lines, ok = fetch(ser, command)
        if lines and lines[-1].startswith('@err'):
            sys.exit('The radio answered "%s". Is TONE OUT open on the radio?' % lines[-1])
        got = [checked(l) for l in lines]
        if ok and None not in got and whole(got):
            return got
    sys.exit('The radio did not give a clean answer to "!%s". %s' % (
        command, 'Try again; check the plug.' if got else 'No answer: is the port right, and TONE OUT open?'))


def table(ser, what, n):
    """The n lines of a table, 16 at a time, each split into its number, the values and the rest."""
    out = []
    while len(out) < n:
        at, want = len(out), min(16, n - len(out))
        out += ask(ser, 'app tone %s %d' % (what, at), lambda g: len(g) == want and all(
            l.startswith('@%s %d ' % (what, at + i)) for i, l in enumerate(g)))
    return out


def sets(ser, n):
    out = []
    for l in table(ser, 'set', n):
        p = l.split(' ', 8)
        a, b, a_s, b_s, alert, count = (int(x) for x in p[2:8])
        out.append(dict(a=a / 10, b=b / 10, a_s=a_s / 10, b_s=b_s / 10, alert=bool(alert), count=count,
                        name=p[8] if len(p) > 8 else ''))
    return out


def head(ser):
    p = ask(ser, 'app tone')[0].split()
    return dict(zip(('sets', 'log', 'raw', 'clock', 'on', 'level'), (int(x) for x in p[2:8])))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True, help="the cable's COM port, e.g. COM5")
    ap.add_argument('--name', nargs=2, metavar=('NUMBER', 'TEXT'), help='name a page')
    ap.add_argument('--alert', nargs=2, metavar=('NUMBER', 'ON_OFF'), help='alert on or off for a page')
    ap.add_argument('--out', help='name of the .csv')
    a = ap.parse_args()
    name = None
    if a.name:
        name = a.name[1].upper().strip()
        if not a.name[0].isdigit() or len(name) > 14 or not re.fullmatch(r'[ -~]*', name):
            sys.exit('--name takes a number and a text of at most 14 plain characters.')
    if a.alert and not (a.alert[0].isdigit() and a.alert[1].lower() in ('on', 'off')):
        sys.exit('--alert takes a number, and on or off.')
    try:
        import serial
    except ImportError:
        sys.exit('pyserial is missing: py -m pip install pyserial')
    try:
        ser = serial.serial_for_url(a.port, 115200, timeout=0.05)
    except Exception as e:
        sys.exit('Cannot open %s: %s\n(Stop radiomon.py and close the web page, then try again.)' % (a.port, e))
    try:
        h = head(ser)
        for what in (a.name, a.alert):
            if what and int(what[0]) >= h['sets']:
                sys.exit('There is no page number %s; the radio knows %d (0 is the first).' % (what[0], h['sets']))
        if a.name:
            ask(ser, 'app tone name %d %s' % (int(a.name[0]), name))
            if sets(ser, h['sets'])[int(a.name[0])]['name'] != name:
                sys.exit('The name did not arrive whole. Try again.')
        if a.alert:
            on = a.alert[1].lower() == 'on'
            ask(ser, 'app tone alert %d %d' % (int(a.alert[0]), on))
            if sets(ser, h['sets'])[int(a.alert[0])]['alert'] != on:
                sys.exit('The alert setting did not arrive. Try again.')
        now = datetime.datetime.now()
        ask(ser, 'app tone clock %d' % (now.hour * 3600 + now.minute * 60 + now.second))
        h = head(ser)
        known = sets(ser, h['sets'])
        log = [[int(x) for x in l.split()[2:]] for l in table(ser, 'log', h['log'])]
        raw = [[int(x) for x in l.split()[2:]] for l in table(ser, 'raw', h['raw'])]
        now = datetime.datetime.now()
    finally:
        ser.close()

    def when(ago, minute):
        if ago >= 0:
            return (now - datetime.timedelta(seconds=ago)).strftime('%Y-%m-%d %H:%M:%S')
        return '%02d:%02d, day not known' % divmod(minute, 60) if minute >= 0 else 'before, time not known'

    def tones(s):
        return '%.1f + %.1f Hz' % (s['a'], s['b']) if s['b'] else '%.1f Hz, long' % s['a']

    out = a.out or now.strftime('tone_out_%Y%m%d_%H%M%S.csv')
    with open(out, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['number', 'name', 'first tone Hz', 'seconds', 'second tone Hz', 'seconds', 'alert', 'times heard'])
        for i, s in enumerate(known):
            w.writerow([i, s['name'], s['a'], s['a_s'], s['b'] or '', s['b_s'] or '', 'on' if s['alert'] else 'off', s['count']])
        w.writerow([])
        w.writerow(['paged at', 'number', 'name', 'tones'])
        for i, ago, minute in log:
            w.writerow([when(ago, minute), i, known[i]['name'], tones(known[i])])
        w.writerow([])
        w.writerow(['single tone ended at', 'Hz', 'seconds'])
        for f, ms, ago in reversed(raw):
            w.writerow([(now - datetime.timedelta(milliseconds=ago)).strftime('%Y-%m-%d %H:%M:%S'), f / 10, ms / 1000])
    print('The app\'s clock is set to %s.' % now.strftime('%H:%M'))
    print('%d pages known%s' % (len(known), ':' if known else '.'))
    for i, s in enumerate(known):
        print('  %2d  %-14s  %-22s heard %d  %s' % (i, s['name'] or '-', tones(s), s['count'], 'ALERT' if s['alert'] else ''))
    if log:
        print('Last heard:')
        for i, ago, minute in log[-10:]:
            print('  %s  %s' % (when(ago, minute), known[i]['name'] or tones(known[i])))
    print('Saved %s' % out)


if __name__ == '__main__':
    main()
