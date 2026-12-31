#!/usr/bin/env python3
"""Fetch what the SAME DECODER app kept from the radio: its readings, the texts and the sound of the tones.

    py same_dump.py --port COM5

SAME DECODER (or SAME 0.3 to 0.5) must be open on the radio (it also shows what it stored before the radio was off). Stop radiomon.py first
(Ctrl+C) and close the web page, so the port is free. It writes same_<date>_<time>.txt, and a .wav you can play if sound
was kept. Nothing on the radio is changed.

Every line carries a checksum. Received bytes have bit 7 cleared, which repairs what this cable flips, and a line that is
still wrong is asked for again. Don't run it during a test or an alert: the radio may miss sound while it answers.
"""
import argparse
import datetime
import sys
import time
import wave

ADJ = (-1, -1, -1, -1, 2, 4, 6, 8)
STEP = (
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060,
    1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132,
    7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767)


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


def ask(ser, command, whole):
    """Ask until every line is right and whole(lines) says nothing is missing."""
    got = []
    for _ in range(6):
        lines, ok = fetch(ser, command)
        if lines and lines[-1].startswith('@err'):
            sys.exit('The radio answered "%s". Is SAME DECODER open on the radio?' % lines[-1])
        got = [checked(l) for l in lines]
        if ok and None not in got and whole(got):
            return got
    sys.exit('The radio did not give a clean answer to "!%s". %s' % (
        command, 'Try again; check the plug.' if got else 'No answer: is the port right, and SAME DECODER open?'))


def sound(data):
    """IMA ADPCM, low half first, to 16-bit samples."""
    pred = idx = 0
    out = []
    for b in data:
        for c in (b & 15, b >> 4):
            step = STEP[idx]
            d = step >> 3
            if c & 4:
                d += step
            if c & 2:
                d += step >> 1
            if c & 1:
                d += step >> 2
            pred = max(-32768, min(32767, pred - d if c & 8 else pred + d))
            idx = max(0, min(88, idx + ADJ[c & 7]))
            out.append(pred)
    return out


def write_wav(name, x):
    rest = sum(x) / len(x)
    top = max(1.0, max(abs(v - rest) for v in x))
    with wave.open(name, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(8000)
        w.writeframes(b''.join(int((v - rest) * 26000 / top).to_bytes(2, 'little', signed=True) for v in x))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', required=True, help="the cable's COM port, e.g. COM5")
    ap.add_argument('--out', help='name of the files, without an ending (default same_<date>_<time>)')
    a = ap.parse_args()
    try:
        import serial
    except ImportError:
        sys.exit('pyserial is missing: py -m pip install pyserial')
    try:
        ser = serial.serial_for_url(a.port, 115200, timeout=0.05)
    except Exception as e:
        sys.exit('Cannot open %s: %s\n(Stop radiomon.py and close the web page, then try again.)' % (a.port, e))
    now = datetime.datetime.now()
    name = a.out or now.strftime('same_%Y%m%d_%H%M%S')
    try:
        lines = ask(ser, 'app same', lambda g: any(l.startswith('@sound ') for l in g))
        size = int(next(l for l in lines if l.startswith('@sound ')).split()[1])
        data = b''
        while len(data) < size:
            at, want = len(data), min(512, size - len(data))

            def block(g):
                p = [l.split() for l in g]
                return (all(len(q) == 3 and q[0] == '@d' for q in p) and [int(q[1], 16) for q in p] ==
                        list(range(at, at + want, 32)) and sum(len(q[2]) for q in p) == 2 * want)
            data += b''.join(bytes.fromhex(l.split()[2]) for l in ask(ser, 'app same snd %d' % (at // 512), block))
            print('\rSound: %d of %d bytes' % (len(data), size), end='', flush=True)
        if size:
            print()
    finally:
        ser.close()
    with open(name + '.txt', 'w') as fh:
        fh.write('# SAME dump, %s\n' % now.isoformat(timespec='seconds'))
        fh.write('\n'.join(lines) + '\n')
        for i in range(0, len(data), 32):
            fh.write('@d %04X %s\n' % (i, data[i:i + 32].hex().upper()))
    print('Saved %s.txt' % name)
    if data:
        x = sound(data)
        write_wav(name + '.wav', x)
        print('Saved %s.wav, %.1f seconds' % (name, len(x) / 8000.0))
    else:
        print('No sound was kept: the app has not noticed the tones.')
    for l in lines:
        if l.startswith(('@best', '@copy', '@same', '@input')):
            print('  ' + l)


if __name__ == '__main__':
    main()
