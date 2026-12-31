#!/usr/bin/env python3
"""Read the test log of SWITCHBOARD 16 and later: what the apps heard and decided.

    py testlog.py --port COM5              what is there now
    py testlog.py --port COM5 --follow     and everything new, until Ctrl+C

WX WATCH and TONE OUT write to it, open or in the background. It holds the last 48 lines since the radio was switched on.
Every line goes to the screen and into testlog_<date>_<time>.csv: time, seconds since power-on, app, text. Nothing on the
radio is changed. Close the web page and other programs that use the port first, so it is free.

Every line carries a checksum. Received bytes have bit 7 cleared, which repairs what this cable flips, and a line that is
still wrong is asked for again. Each answer takes the radio a few milliseconds.
"""
import argparse
import csv
import datetime
import sys
import time


def fetch(ser, command, timeout=3.0):
    """One monitor command: (its '@' lines, ended with @ok)."""
    ser.reset_input_buffer()
    ser.write(b'\r\n!' + command.encode('ascii') + b'\r\n')
    buf, out, end = b'', [], time.time() + timeout
    while time.time() < end:
        buf += bytes(x & 0x7F for x in ser.read(512))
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
        x = (x * 31 + ord(c)) & 0xFFFF
    return body if sep and sum_ == '%04X' % x else None


def block(ser, n):
    """Lines from number n on: ([(number, ms, app, text)], the next number, the radio's ms now)."""
    refused = False
    for _ in range(6):
        lines, ok = fetch(ser, 'log %x' % n)
        refused = bool(lines) and lines[-1].startswith('@err')
        got = [checked(l) for l in lines]
        if not ok or not got or None in got or not got[-1].startswith('@log '):
            continue
        rows = []
        for l in got[:-1]:
            _, number, ms, rest = l.split(' ', 3)
            app, _, text = rest.partition('|')
            rows.append((int(number, 16), int(ms, 16), app, text))
        _, following, now = got[-1].split()
        return rows, int(following, 16), int(now, 16)
    if refused:
        sys.exit('The radio has no test log: SWITCHBOARD 16 or later is needed.')
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True, help="the cable's COM port, e.g. COM5")
    ap.add_argument('--follow', action='store_true', help='go on until Ctrl+C')
    ap.add_argument('--out', help='name of the file (default testlog_<date>_<time>.csv)')
    a = ap.parse_args()
    try:
        import serial
    except ImportError:
        sys.exit('pyserial is missing: py -m pip install pyserial')
    try:
        ser = serial.serial_for_url(a.port, 115200, timeout=0.05)
    except Exception as e:
        sys.exit('Cannot open %s: %s\n(Close the web page and other programs that use it, then try again.)' % (a.port, e))
    name = a.out or datetime.datetime.now().strftime('testlog_%Y%m%d_%H%M%S.csv')
    n, last_ms, total = 0, 0, 0
    with open(name, 'w', newline='', encoding='utf-8') as fh:
        w = csv.writer(fh)
        w.writerow(['time', 'radio_s', 'app', 'text'])
        try:
            while True:
                r = block(ser, n)
                if r is None:
                    if not a.follow:
                        sys.exit('The radio did not give a clean answer. Is the port right? Check the plug and try again.')
                    time.sleep(2)
                    continue
                rows, following, now = r
                if now < last_ms:
                    print('--- the radio was restarted ---')
                    n, last_ms = 0, now
                    if following and not rows:
                        continue
                last_ms = now
                if rows and rows[0][0] > n and total:
                    print('--- %d lines missed ---' % (rows[0][0] - n))
                for number, ms, app, text in rows:
                    t = datetime.datetime.now() - datetime.timedelta(milliseconds=now - ms)
                    print('%s  %-12s %s' % (t.strftime('%H:%M:%S'), app, text))
                    w.writerow([t.isoformat(sep=' ', timespec='milliseconds'), '%.3f' % (ms / 1000), app, text])
                    total += 1
                fh.flush()
                n = following
                if not rows:
                    if not a.follow:
                        break
                    time.sleep(1)
        except KeyboardInterrupt:
            pass
        finally:
            ser.close()
    print('%d lines saved in %s' % (total, name))


if __name__ == '__main__':
    main()
