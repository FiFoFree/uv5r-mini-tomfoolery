#!/usr/bin/env python3
"""Lists for MINI SAT 4.0, ID SCANNER 1.0 and TONE OUT 0.3 (or later). Open the app on the radio first: this works with the one that is open.

    py -m pip install pyserial                          once
    py radio_lists.py --port COM5 show                 what the app has now
    py radio_lists.py --port COM5 save my.csv          the same, into a file for Excel or Notepad
    py radio_lists.py --port COM5 load my.csv          adds the file's lines to the app's, or updates them
    py radio_lists.py --port COM5 load my.csv --replace    only the file's lines stay
    py radio_lists.py --port COM5 remove 43678         takes lines out: a catalog number, an ID, or a department's name

MINI SAT only (these need the internet; every use also sets the app's clock):
    py radio_lists.py --port COM5 orbits               fresh orbits for all its satellites, every few days for low ones
    py radio_lists.py --port COM5 add 25544 43678      new satellites by catalog number, with their signals

The columns:
    MINI SAT     norad, satellite (7 letters), signal (9 letters), mode (FM or USB), downlink MHz, uplink MHz (may be empty)
    ID SCANNER   id (M and 4 characters for MDC1200, D and the digits for DTMF, T and the tone), name (10 letters)
    TONE OUT     name (14 letters), first tone Hz, seconds, second tone Hz, seconds, alert (on or off). No second tone: one long one

Close the web page and other programs that use the port. Nothing changes on the radio unless the whole list arrives right.
Orbits: CelesTrak. Signals: SatNOGS DB (db.satnogs.org), CC BY-SA 4.0.
"""
import argparse
import csv
import datetime
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request
import zlib

APPS = {'SAT': 'MINI SAT', 'ID': 'ID SCANNER', 'TONE': 'TONE OUT'}
COLUMNS = {'SAT': ['norad', 'satellite', 'signal', 'mode', 'downlink MHz', 'uplink MHz'],
           'ID': ['id', 'name'],
           'TONE': ['name', 'first tone Hz', 'seconds', 'second tone Hz', 'seconds 2', 'alert']}
ORBIT_URL = 'https://celestrak.org/NORAD/elements/gp.php?CATNR=%d&FORMAT=csv'
SIGNAL_URL = 'https://db.satnogs.org/api/transmitters/?format=json&satellite__norad_cat_id=%d'
CACHE = os.path.join(os.path.expanduser('~'), '.radio_lists_orbits.json')
MAX_SATS, MAX_SIGNALS, MAX_ADDED = 16, 24, 3
Y2K = datetime.datetime(2000, 1, 1)


class Problem(Exception):
    pass


# ---------------------------------------------------------------- the radio
class Radio:
    def __init__(self, port):
        try:
            import serial
        except ImportError:
            raise Problem('pyserial is missing: py -m pip install pyserial')
        try:
            self.ser = serial.serial_for_url(port, 115200, timeout=0.05)
        except Exception as e:
            raise Problem('Cannot open %s: %s\nClose the web page and other programs that use it.' % (port, e))

    def ask(self, command, timeout=3.0):
        """One command: its '@' lines, and True (@ok), False (@err) or None (no answer). The cable may flip bit 7."""
        self.ser.reset_input_buffer()
        self.ser.write(b'\r\n!app ' + command.encode('ascii') + b'\r\n')
        buf, out, end = b'', [], time.time() + timeout
        while time.time() < end:
            buf += bytes(x & 0x7F for x in self.ser.read(512))
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                t = raw.decode('ascii', 'replace').rstrip('\r')
                if t == '@ok':
                    return out, True
                if t.startswith('@err'):
                    return out, False
                if t.startswith('@'):
                    out.append(t)
        return out, None

    def good(self, command, start):
        """The answer's lines without their sums, all of them right; None if the app doesn't know the command."""
        for _ in range(10):
            out, ok = self.ask(command)
            if ok is False:
                return None
            lines = []
            for l in out:
                if not l.startswith(start):
                    continue
                body, sep, total = l.rpartition(' *')
                x = 0
                for c in body:
                    x = (x * 31 + ord(c)) & 0xFFFF
                if not sep or total != '%04X' % x:
                    break
                lines.append(body)
            else:
                if ok and lines:
                    return lines
        raise Problem('No clean answer from the radio. Check the port and the plug, and that the app is open.')

    def head(self):
        got = self.good('list', '@list ')
        if not got:
            raise Problem('The radio answers, but no app that takes a list is open.\n'
                          'Open MINI SAT 4.0, ID SCANNER 1.0 or TONE OUT 0.3 (or later) on it.')
        p = got[0].split()
        return p[1], int(p[2]), int(p[3]), p[4] == '1'

    def rows(self, n):
        out = []
        while len(out) < n:
            got = self.good('list get %d' % len(out), '@row ')
            for l in got or []:
                p = l.split(' ', 2)
                if len(p) < 3 or int(p[1]) != len(out):
                    break
                out.append(p[2])
            if not got:
                raise Problem('The list changed while it was read. Try again.')
        return out

    def send(self, rows):
        def sure(command, what):
            for _ in range(6):
                ok = self.ask(command)[1]
                if ok:
                    return
                if ok is False and not command.startswith('list row'):
                    break
            raise Problem('The radio did not take %s. Its list is as it was.' % what)
        crc = zlib.crc32(''.join(r + '\n' for r in rows).encode('ascii'))
        sure('list begin %d' % len(rows), 'the start of the list')
        for i, r in enumerate(rows):
            sure('list row %d %s' % (i, r), 'the line "%s"' % r)
        for _ in range(4):             # refused the second time if only the answer was lost: what is there then tells
            if self.ask('list end %d' % crc, 5.0)[1] is not None:
                break
        kind, n, most, saved = self.head()
        if n != len(rows) or self.rows(n) != rows:
            raise Problem('The radio did not take the list. Try again.')
        for _ in range(20):
            if saved:
                return True
            time.sleep(1)
            saved = self.head()[3]
        return False


# ---------------------------------------------------------------- the lines of each app, as dictionaries by COLUMNS
def text(s, most, what):
    s = str(s).strip().upper()
    if not s or len(s) > most or not re.fullmatch(r'[ -_]+', s):
        raise Problem('%s "%s": 1 to %d letters, figures or signs, please.' % (what, s, most))
    return s


def number(s, what):
    try:
        return float(str(s).strip())
    except ValueError:
        raise Problem('%s "%s" is not a number.' % (what, s))


def norad(s):
    if not re.fullmatch(r'\d{1,9}', str(s).strip()) or not int(s):
        raise Problem('Catalog number "%s" is not one.' % s)
    return int(s)


def alike(a, b):                       # TONE OUT's own measure, in Hz
    return abs(a - b) <= max(2.0, min(a, b) / 160)


def clean(kind, r):
    """A line of a file, checked and in the form that comes back from the radio."""
    if kind == 'SAT':
        mode = str(r['mode']).strip().upper()
        if mode not in ('FM', 'USB'):
            raise Problem('Mode "%s" of %s: FM or USB.' % (r['mode'], r['signal']))
        down = number(r['downlink MHz'], 'Downlink')
        up = number(r['uplink MHz'], 'Uplink') if str(r['uplink MHz']).strip() else 0
        if not 18 <= down <= 1300 or not 0 <= up <= 10000:
            raise Problem('%s: downlink 18 to 1300 MHz.' % r['signal'])
        return dict(zip(COLUMNS[kind], [norad(r['norad']), text(r['satellite'], 7, 'Satellite'), text(r['signal'], 9, 'Signal'), mode,
                                        '%.5f' % down, '%.5f' % up if up else '']))
    if kind == 'ID':
        i = str(r['id']).strip().upper()
        if not re.fullmatch(r'M[0-9A-F]{4}|D[0-9A-D*#]{2,10}|T[0-9A-Z.]{1,10}', i):
            raise Problem('ID "%s": M and 4 characters 0-9 A-F, D and 2 to 10 digits, or T and a tone.' % r['id'])
        return {'id': i, 'name': text(r['name'], 10, 'Name')}
    a, b = number(r['first tone Hz'], 'First tone'), str(r['second tone Hz']).strip()
    b = number(b, 'Second tone') if b else 0
    for f in (a, b):
        if f and not 250 <= f <= 3200 or not a:
            raise Problem('%s: tones are 250 to 3200 Hz.' % r['name'])
    s1 = number(r['seconds'], 'Seconds') if str(r['seconds']).strip() else (1 if b else 8)
    s2 = number(r['seconds 2'], 'Seconds') if str(r['seconds 2']).strip() else (3 if b else 0)
    if not 0 <= s1 <= 25.5 or not 0 <= s2 <= 25.5:
        raise Problem('%s: a tone lasts 25.5 seconds at most.' % r['name'])
    alert = str(r['alert']).strip().lower() or 'off'
    if alert not in ('on', 'off'):
        raise Problem('%s: alert is on or off.' % r['name'])
    n = str(r['name']).strip()
    return dict(zip(COLUMNS[kind], [text(n, 14, 'Name') if n else '', '%.1f' % a, '%.1f' % s1, '%.1f' % b if b else '',
                                    '%.1f' % s2 if b else '', alert]))


def same(kind, a, b):
    if kind == 'SAT':
        return a['norad'] == b['norad'] and a['signal'] == b['signal']
    if kind == 'ID':
        return a['id'] == b['id']
    x, y = float(a['second tone Hz'] or 0), float(b['second tone Hz'] or 0)
    return alike(float(a['first tone Hz']), float(b['first tone Hz'])) and (alike(x, y) if x and y else x == y)


def from_radio(kind, rows):
    """The app's rows as lines, and for MINI SAT the orbits it has: {number: the ten figures after it}."""
    if kind == 'ID':
        return [dict(zip(COLUMNS[kind], r.split(' ', 1))) for r in rows], {}
    if kind == 'TONE':
        out = []
        for r in rows:
            a, b, a_s, b_s, alert, name = r.split(' ', 5)
            out.append(clean(kind, dict(zip(COLUMNS[kind], ['' if name == '-' else name, int(a) / 10, int(a_s) / 10, int(b) / 10 if int(b) else '',
                                                            int(b_s) / 10, 'on' if alert == '1' else 'off']))))
        return out, {}
    sats, orbits, out = [], {}, []
    for r in rows:
        p = r.split(' ')
        if p[0] == 'O':
            sats.append((int(p[1]), ' '.join(p[11:])))
            orbits[int(p[1])] = [int(x) for x in p[2:11]]
        else:
            n, name = sats[int(p[1])]
            out.append(clean(kind, dict(zip(COLUMNS[kind], [n, name, ' '.join(p[5:]), 'USB' if p[2] == '1' else 'FM', int(p[3]) / 1e5,
                                                            int(p[4]) / 1e5 or '']))))
    return out, orbits


def to_radio(kind, lines, orbits):
    if kind == 'ID':
        return ['%s %s' % (l['id'], l['name']) for l in lines]
    if kind == 'TONE':
        tenth = lambda s: round(float(s or 0) * 10)
        return ['%d %d %d %d %d %s' % (tenth(l['first tone Hz']), tenth(l['second tone Hz']), tenth(l['seconds']), tenth(l['seconds 2']),
                                       l['alert'] == 'on', l['name'] or '-') for l in lines]
    sats = {}
    for l in lines:
        sats.setdefault(l['norad'], l['satellite'])
    at = {n: i for i, n in enumerate(sats)}
    return ['O %d %s %s' % (n, ' '.join(str(x) for x in orbits[n]), name) for n, name in sats.items()] + \
           ['S %d %d %d %d %s' % (at[l['norad']], l['mode'] == 'USB', round(float(l['downlink MHz']) * 1e5),
                                  round(float(l['uplink MHz'] or 0) * 1e5), l['signal']) for l in lines]


def check(kind, lines, most):
    for i, a in enumerate(lines):
        for b in lines[:i]:
            if same(kind, a, b):
                raise Problem('Twice in the list, or too close to tell apart: %s and %s.' % (label(kind, b), label(kind, a)))
    if kind == 'SAT':
        n = len({l['norad'] for l in lines})
        if not n:
            raise Problem('MINI SAT needs at least one satellite.')
        if n > MAX_SATS or len(lines) > MAX_SIGNALS:
            raise Problem('%d satellites with %d signals: MINI SAT takes %d with %d.' % (n, len(lines), MAX_SATS, MAX_SIGNALS))
        names = [l['signal'] for l in lines]
        for x in names:
            if names.count(x) > 1:
                raise Problem('Two signals are called %s. Give each its own name.' % x)
    elif len(lines) > most:
        raise Problem('%d lines: %s takes %d.' % (len(lines), APPS[kind], most))


def label(kind, l):
    if kind == 'SAT':
        return '%s (%d)' % (l['signal'], l['norad'])
    if kind == 'ID':
        return '%s %s' % (l['id'], l['name'])
    return '%s %s' % (l['name'] or 'unnamed', ' + '.join(x for x in (l['first tone Hz'], l['second tone Hz']) if x))


# ---------------------------------------------------------------- the internet
def fetch(url):
    """The page's text. Anything but a good answer stops all of it: that is what CelesTrak asks of programs."""
    req = urllib.request.Request(url, headers={'User-Agent': 'radio-lists/1.0'})
    try:
        with urllib.request.urlopen(req, timeout=30) as r:
            if r.status != 200:
                raise Problem('%s answered %d.' % (url.split('/')[2], r.status))
            return r.read().decode('utf-8', 'replace')
    except urllib.error.HTTPError as e:
        raise Problem('%s answered %d. Try again later.' % (url.split('/')[2], e.code))
    except (urllib.error.URLError, OSError) as e:
        raise Problem('Cannot reach %s: %s' % (url.split('/')[2], e))


def orbit_figures(r):
    """CelesTrak's CSV line as MINI SAT's whole numbers: seconds since 2000, ms, turns a day x 1e8, its half rate x 1e8, degrees x 1e4,
    eccentricity x 1e7."""
    t = datetime.datetime.fromisoformat(r['EPOCH'][:26]) - Y2K
    turn = lambda k: round(float(r[k]) * 1e4) % 3600000
    rate = max(-10 ** 8, min(10 ** 8, round(float(r['MEAN_MOTION_DOT']) * 1e8)))
    return [t.days * 86400 + t.seconds, t.microseconds // 1000, round(float(r['MEAN_MOTION']) * 1e8), rate,
            round(float(r['INCLINATION']) * 1e4), turn('RA_OF_ASC_NODE'), turn('ARG_OF_PERICENTER'), turn('MEAN_ANOMALY'),
            round(float(r['ECCENTRICITY']) * 1e7)]


def orbits_for(numbers):
    """{number: (figures, the catalog's name)}. CelesTrak has new ones every two hours: not asked again before."""
    try:
        with open(CACHE, encoding='utf-8') as fh:
            kept = json.load(fh)
    except (OSError, ValueError):
        kept = {}
    out = {}
    for n in numbers:
        k = kept.get(str(n))
        if not k or not 0 <= time.time() - k[0] < 7200:
            body = fetch(ORBIT_URL % n)
            rows = list(csv.DictReader(body.splitlines()))
            if not rows or not rows[0].get('EPOCH'):
                print('%d: CelesTrak has no orbit for it.' % n)
                continue
            k = kept[str(n)] = [time.time(), orbit_figures(rows[0]), rows[0]['OBJECT_NAME']]
            try:
                with open(CACHE, 'w', encoding='utf-8') as fh:
                    json.dump(kept, fh)
            except OSError:
                pass
            time.sleep(0.3)
        out[n] = (k[1], k[2])
    return out


def short(name):
    """ISS (ZARYA) is ISS, OSCAR 7 (AO-7) is AO-7."""
    name = name.upper()
    m = re.search(r'\b([A-Z]{2}-\d{1,3})\b', name)
    return (m.group(1) if m else re.sub(r'[^ -_]', '', re.sub(r'\s*[(\[].*', '', name))[:7].strip()) or 'SAT'


def signals_for(n, name):
    """The satellite's working signals this radio can hear, one for each frequency."""
    out, seen = [], set()
    for t in json.loads(fetch(SIGNAL_URL % n)):
        f = t.get('downlink_low')
        if not f or not t.get('alive', True) or t.get('status', 'active') != 'active':
            continue
        if t.get('downlink_high'):
            f = (f + t['downlink_high']) / 2          # a transponder: its middle
        mhz = round(f / 1e6, 5)
        if not (108 <= mhz <= 174 or 200 <= mhz <= 260 or 350 <= mhz <= 520) or mhz in seen:
            continue
        seen.add(mhz)
        mode = str(t.get('mode') or 'FM').upper()
        usb = mode in ('CW', 'USB', 'LSB', 'SSB', 'AM') or 'PSK' in mode or bool(t.get('downlink_high'))
        voice = mode in ('FM', 'CW', 'USB', 'LSB', 'SSB', 'AFSK')
        out.append((not voice, mhz, 'USB' if usb else 'FM', (t.get('uplink_low') or 0) / 1e6, '%s, %s' % (t.get('description'), mode)))
    out.sort(key=lambda s: s[0])                       # what an ear can use first
    lines = []
    for i, (_, mhz, mode, up, what) in enumerate(out[:MAX_ADDED]):
        lines.append(clean('SAT', dict(zip(COLUMNS['SAT'], [n, name, name if len(out) == 1 else '%s %d' % (name, i + 1), mode, mhz, up or '']))))
        print('  %-9s %s MHz %-3s  %s' % (lines[-1]['signal'], lines[-1]['downlink MHz'], mode, what))
    if len(out) > MAX_ADDED:
        print('  %d more signals left out. All of them: https://db.satnogs.org/satellite/%d' % (len(out) - MAX_ADDED, n))
    return lines


# ---------------------------------------------------------------- the commands
def read_file(path, kind):
    try:
        with open(path, newline='', encoding='utf-8-sig') as fh:
            rows = list(csv.DictReader(fh))
    except (OSError, UnicodeDecodeError) as e:
        raise Problem('Cannot read %s: %s' % (path, e))
    if rows and not set(COLUMNS[kind]) <= set(rows[0]):
        for k, c in COLUMNS.items():
            if set(c) <= set(rows[0]):
                raise Problem('%s is a list for %s, but %s is open on the radio.' % (path, APPS[k], APPS[kind]))
        raise Problem('%s needs the columns: %s' % (path, ', '.join(COLUMNS[kind])))
    out = []
    for i, r in enumerate(rows):
        r = {c: r.get(c) or '' for c in COLUMNS[kind]}
        if any(str(v).strip() for v in r.values()):
            try:
                out.append(clean(kind, r))
            except Problem as e:
                raise Problem('%s, line %d: %s' % (path, i + 2, e))
    return out


def set_clock(radio, kind):
    if kind == 'SAT':
        for _ in range(4):
            n = datetime.datetime.now(datetime.timezone.utc)
            t = n.replace(microsecond=0) + datetime.timedelta(seconds=1)
            time.sleep(max(0, (t - n).total_seconds() - 0.02))
            if radio.ask('utc ' + t.strftime('%Y%m%d%H%M%S'))[1]:
                return
    elif kind == 'TONE':
        n = datetime.datetime.now()
        radio.ask('tone clock %d' % (n.hour * 3600 + n.minute * 60 + n.second))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True, help="the cable's port, e.g. COM5")
    sub = ap.add_subparsers(dest='do', required=True, metavar='show | save | load | remove | orbits | add')
    sub.add_parser('show')
    p = sub.add_parser('save')
    p.add_argument('file')
    p = sub.add_parser('load')
    p.add_argument('file')
    p.add_argument('--replace', action='store_true', help="only the file's lines stay")
    p = sub.add_parser('remove')
    p.add_argument('what', nargs='+')
    sub.add_parser('orbits')
    p = sub.add_parser('add')
    p.add_argument('number', nargs='+')
    a = ap.parse_args()
    radio = Radio(a.port)
    try:
        kind, n, most, _ = radio.head()
        set_clock(radio, kind)
        rows = radio.rows(n)
        have, orbits = from_radio(kind, rows)
        print('%s has %d line%s.' % (APPS[kind], len(have), '' if len(have) == 1 else 's'))
        if a.do in ('orbits', 'add') and kind != 'SAT':
            raise Problem('"%s" is for MINI SAT, but %s is open on the radio.' % (a.do, APPS[kind]))
        if a.do == 'show':
            for l in have:
                print('  ' + '  '.join(('%-14s' if c in ('name', 'signal', 'satellite') else '%-8s') % l[c] for c in COLUMNS[kind]).rstrip())
            return
        if a.do == 'save':
            with open(a.file, 'w', newline='', encoding='utf-8') as fh:
                w = csv.DictWriter(fh, COLUMNS[kind])
                w.writeheader()
                w.writerows(have)
            print('Saved in %s.' % a.file)
            return
        new = list(have)
        want = set()                                   # satellites to get orbits for
        if a.do == 'load':
            lines = read_file(a.file, kind)
            check(kind, lines, most) if lines or a.replace else None
            if a.replace:
                new = lines
            else:
                for l in lines:
                    at = [i for i, h in enumerate(new) if same(kind, h, l)]
                    if at:
                        new[at[0]] = l
                    else:
                        new.append(l)
            if kind == 'SAT':                          # one name for all the signals of a satellite: the file's
                names = {l['norad']: l['satellite'] for l in lines}
                new = [dict(l, satellite=names.get(l['norad'], l['satellite'])) for l in new]
                want = {l['norad'] for l in new}
        elif a.do == 'remove':
            for w in a.what:
                w = w.strip().upper()
                left = [l for l in new if w not in ([str(l['norad']), l['satellite'], l['signal']] if kind == 'SAT' else [l.get('id'), l['name']])]
                print('%s: %s' % (w, 'not in the list' if len(left) == len(new) else 'taken out'))
                new = left
        elif a.do == 'orbits':
            want = set(orbits)
        elif a.do == 'add':
            for x in dict.fromkeys(norad(x) for x in a.number):
                if x in orbits:
                    print('%d is in the list already.' % x)
                    continue
                got = orbits_for([x])
                if x not in got:
                    continue
                name = short(got[x][1])
                print('%s (%d)' % (got[x][1], x))
                lines = signals_for(x, name)
                if not lines:
                    print('  No working signal that this radio can hear.')
                new += lines
                orbits[x] = got[x][0]
        if kind == 'SAT':
            try:
                for x, (figures, _) in orbits_for(sorted(want)).items():
                    orbits[x] = figures
            except Problem as e:
                if a.do == 'orbits':
                    raise
                print('%s\nThe orbits the radio has are used.' % e)
            for x in sorted({l['norad'] for l in new} - set(orbits)):
                print('%d is left out: there is no orbit for it.' % x)
            new = [l for l in new if l['norad'] in orbits]
        check(kind, new, most)
        out = to_radio(kind, new, orbits)
        if out == rows:
            print('Nothing to change.')
            return
        saved = radio.send(out)
        print('%s now has %d line%s%s' % (APPS[kind], len(new), '' if len(new) == 1 else 's', ', saved on the radio.' if saved else
              '. The radio has not saved them yet: leave the app open a little longer.'))
    finally:
        radio.ser.close()


if __name__ == '__main__':
    try:
        main()
    except Problem as e:
        sys.exit(str(e))
