# UV-5R Mini Tomfoolery

Apps for the Baofeng UV-5R Mini, and **SWITCHBOARD**, a modified firmware for it. Based on
**[Open UV-5R Mini](https://github.com/MegaTheLEGEND/Open-UV5R-Mini)** by MegaTheLEGEND and its contributors, without whom none of this
would exist. This is a hobby project of its own, not an official part of that one. Please don't report problems with it there.

## Read this first

- **This is experimental.** It was tried on one or two radios. Much of it has only run on a PC or in an emulator; the tables below
  say which. Expect bugs, hangs and lost settings.
- **SWITCHBOARD is for NRFB radios only.** There are two kinds of UV-5R Mini, NRF and NRFB. Never flash a file made for one kind onto
  the other. To see which you have, switch the radio off, then hold **8** while you switch it on. It has never been tried on an NRF radio.
- **Flashing can leave a radio that doesn't start.** Getting it back can mean opening the case. First
  [back up your radio's flash](https://github.com/MegaTheLEGEND/Open-UV5R-Mini/blob/main/docs/DUMP.md), which holds its calibration, and
  read [Open UV-5R Mini's own notes](https://github.com/MegaTheLEGEND/Open-UV5R-Mini#readme) on your kind of radio. Never write one
  radio's backup to another: it would overwrite the calibration.
- **Not for safety use.** WX WATCH, SAME DECODER and TONE OUT can miss alerts and pages, or alarm for nothing. Keep a real weather radio,
  pager or phone. Don't count on MESH LINK or MINI MESH in an emergency either: a message can be lost.
- **You answer for what you transmit.** Use only frequencies, power and modes that your license and the radio's approval allow. A
  modified radio may no longer be approved for services such as GMRS, FRS or CB. Never send SAME or EAS codes or pager tones over the air.
- **Listening has rules too.** In some places, receiving, using or passing on certain transmissions is restricted. Check yours.
- **Readings are not measurements.** Signal, noise and loudness figures come straight from the radio chip and are not calibrated.
- **No warranty.** Everything is provided as is, and you use it at your own risk. See the [license](LICENSE.md).
- **Not affiliated** with or endorsed by Baofeng, Open UV-5R Mini, Meshtastic, NOAA or the National Weather Service. Product names belong to their owners.
- The code and texts were written with Claude (AI) and tried out by hand.

## Installing the apps

1. Put [Open UV-5R Mini](https://github.com/MegaTheLEGEND/Open-UV5R-Mini) 1.0.29b on the radio. MESH LINK and MINI MESH need
   [SWITCHBOARD](firmware) instead, and WX WATCH and SAME DECODER do more with SWITCHBOARD 15.
2. In Chrome or Edge, open **[this link](https://megathelegend.github.io/Open-UV5R-Mini/remote.html?add=https%3A%2F%2Fgithub.com%2FFiFoFree%2Fuv5r-mini-tomfoolery%2Ftree%2Fmain%2Fapps)**.
   It adds the ten apps to the Apps page. Or paste this there yourself, under *Apps from other people*:
   `https://github.com/FiFoFree/uv5r-mini-tomfoolery/tree/main/apps`
3. Pick the apps you want and apply. They go into the radio's external flash and leave the firmware alone.

For the test tools, use `https://github.com/FiFoFree/uv5r-mini-tomfoolery/tree/main/test-tools`.

## Apps

"Radio" means it ran on an NRFB radio. "Emulator" means it hasn't run on a real radio, as far as we noted.

| App | What it does | Tried |
| --- | --- | --- |
| [SB HOME](apps/sb-home) | a home screen: 20 s of signal over the local noise, in dB, with a channel wheel | radio, under its old name NEEDLE HOME |
| [MINI SAT](apps/mini-sat) | follows up to 16 satellites, old beacons too, and works out the passes itself | an earlier version on a radio; loading lists only in the emulator |
| [SAME DECODER](apps/same-decoder) | reads the headers of NOAA weather alerts | an earlier version read one real weekly test; since then PC only |
| [WX WATCH](apps/wx-watch) | looks in on a NOAA channel while you listen to another, and alarms | emulator |
| [TONE OUT](apps/tone-out) | learns fire and EMS pager tones and alerts for the ones you pick | emulator |
| [ID SCANNER](apps/id-scanner) | scans your channels and shows who is talking, when a radio sends an ID | emulator |
| [AUDIO SCOPE](apps/audio-scope) | live spectrum and waterfall of the received sound | an earlier version on a radio |
| [NOISE FINDER](apps/noise-finder) | walk up to whatever makes radio noise | emulator |
| [MESH LINK](apps/mesh-link) | keeps the radio connected to a node running Meshtastic firmware while other apps are open | radio |
| [MINI MESH](apps/mini-mesh) | chats, nodes and writing on top of MESH LINK | radio, but not every feature |

[Test tools](test-tools), made to answer one question each: AUDIO BOOST, BEEP TEST, HISS CUT, KEY SOUNDS, LEVELER, MARQUEE, NOISE CHECK,
RX TEST and SQUELCH CHECK. Most were tried on a radio in an earlier version; MARQUEE wasn't, and for RX TEST we have no note.

## Good to know

- **MINI SAT** knows no place at first and says `POS:NONE`; its passes are wrong until you send yours, for example `!app loc 51.48 0.00` and
  `!app tz 0`. With SWITCHBOARD and MESH LINK it takes both from a node with GPS.
- **WX WATCH** alarms for every county at first. With SWITCHBOARD 15, press `*` to choose up to nine counties or marine zones, by
  distance, by state or by code. It then alarms only for those, and doesn't sound again for an alert it already knows.
  SAME DECODER shares the list and shows yours in green.
- **WX WATCH and SAME DECODER on older firmware** still work, but there is no page to choose counties, places and alerts show as codes
  (`017031`, `TOR`), and repeats sound again. To make WX WATCH only yours there, put your FIPS code in `HERE` in
  [wx-watch.c](apps/wx-watch/wx-watch.c) and install it from the Make an app page.
- **Bluetooth** on at the same time can disturb the apps that listen to the received sound.
- **MESH LINK** takes the node's one Bluetooth connection, and messages it reads no longer go to your phone. MESH LINK and MINI MESH go in
  pairs, so update both. What you write goes out over the node's own radio; whether it is encrypted depends on the channel.

## Programs for the PC

They need Python 3 and `pip install pyserial` (`ao7_decode.py` needs `numpy` instead). Close the web page first, so the port is free. They
were tried against a pretend radio or made-up sound, except `same_dump.py`, which has fetched a real recording.

| Program | What it does |
| --- | --- |
| [radio_lists.py](pc/radio_lists.py) | shows, saves and loads the lists of MINI SAT, ID SCANNER and TONE OUT; fresh orbits for MINI SAT |
| [sat_update.py](pc/sat_update.py) | sets MINI SAT's clock and sends it fresh orbits |
| [tone_out.py](pc/tone_out.py) | sets TONE OUT's clock, saves its pages and names them |
| [same_dump.py](pc/same_dump.py) | saves what SAME DECODER heard |
| [ao7_decode.py](pc/ao7_decode.py) | decodes the Morse telemetry of AO-7 from a recording |

## Meshtastic

MESH LINK and MINI MESH are clients for nodes running Meshtastic firmware. Meshtastic® is a registered trademark of Meshtastic LLC.
This project is not affiliated with or endorsed by the Meshtastic project. No warranty is provided - use at your own risk.

## License

[MIT with the Commons Clause](LICENSE.md), the same terms as Open UV-5R Mini: use, change and share it, but don't sell it. If you share it,
credit Open UV-5R Mini and link to it. The list of counties and alerts inside the SWITCHBOARD patch is under the
[Open Database License](licenses/ODbL-1.0.txt) instead. Who else's work is in here: [CREDITS.md](CREDITS.md).
