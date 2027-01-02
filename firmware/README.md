# SWITCHBOARD

A modified firmware for the UV-5R Mini. **Based on [Open UV-5R Mini](https://github.com/MegaTheLEGEND/Open-UV5R-Mini)** 1.0.29b by
MegaTheLEGEND and contributors. Each patch here holds all our changes to its source, so use one
of them, not both:

| Channel | Patch | State |
| --- | --- | --- |
| **Stable** | `SWITCHBOARD-17-1.0.29b.patch` | passed its checks on one real radio: receiving, a short transmission, apps in the background |
| **Beta** | `SWITCHBOARD-20-1.0.29b.patch` | has only run on a PC and in an emulator, as far as we have noted |

**New in the beta since 17:**

- The battery percentage is right: 7.7 V reads 67%, where it read 100% before. It also follows the battery while a home app is open. BATTERY
  LOW comes sooner, and the radio refuses updates below about 7.3 V. A battery that reads less than 8.3 V when full won't reach 100%.
- A background app waits while the open app uses its own sound input. Before, older versions of some apps could restart the radio there.
- ABOUT shows the SWITCHBOARD version, and the bar on the UPDATE screen has the heat map's colors.

**If you have build 16, change to 17 or later.** In 16, WX WATCH and TONE OUT can't listen in the background while a home app such as SB HOME
is on the screen, and with some other apps open, such as MINI MESH, a look for calls could move the receiver off the channel they listen to.
Until then, set HOME APP to NORMAL. 15 and 16 are no longer here, because 17 does all they do.

> **NRFB radios only.** Never put it on an NRF radio. Flashing can leave a radio that doesn't start, and getting it back can mean opening
> the case. Make a [backup](https://github.com/MegaTheLEGEND/Open-UV5R-Mini/blob/main/docs/DUMP.md) first. An NRFB radio that shipped with
> V0.05 must not be sent the stock file for V0.04, see the
> [notes](https://github.com/MegaTheLEGEND/Open-UV5R-Mini#readme). No warranty: you flash it at your own risk.

An earlier build, 13, passed most of its test steps on one NRFB radio;
14 fixed the start of background apps, 15 adds the county and alert lists, 16 lets
an app in the background use the receiver, and 17 fixes two faults in that.

| What | Where in the menu (SYSTEM) | Tried |
| --- | --- | --- |
| Up to three apps running in the background, with icons in the top bar | none | build 13, on a radio |
| Pairing with other Bluetooth devices, for MESH LINK | none | on a radio |
| Time and place shared between apps | none | on a radio |
| Messages between apps | none | on a radio |
| US counties, marine zones and weather alerts by name, and a page to choose up to nine of your own | `*` in WX WATCH and SAME DECODER | PC and emulator |
| Knowing a weather alert that was already heard | none | PC and emulator |
| From build 16: an app in the background may listen elsewhere for a moment. Keys and PTT go first; what happens during calls is up to the app | none | build 16 on a radio with WX WATCH 0.6, no full results |
| From build 16: a test log the apps write to | TEST LOG in the apps, or `pc/testlog.py` | PC and emulator |
| From build 17: a home app can show what a background app reports | none | PC and emulator |
| From build 20: the right battery percentage | always on | PC and emulator |
| A light for new messages | NEWS LIGHT | on a radio |
| A squelch that lets scratchy signals in | SQUELCH TYPE: NEW or STOCK | an earlier version on a radio |
| Even loudness between stations, quieter pager tones | AUTO VOLUME, PAGER TONES | PC and emulator |
| Less hiss between words | HISS CUT, off at first | PC and emulator |
| A sound for each key | KEY SOUND | PC and emulator |
| Key beeps that no longer shrink or scratch | always on | the first fixes, on a radio |

Little room for firmware is left: about 3.5 KB in 17 and less in 20. The receiver stays on while an app listens in the
background, even with the screen off, and that costs battery. How much hasn't been measured.

Settings it adds are kept in spare places. Another firmware may read them differently, so check your settings after changing back.

**NRF radios:** a SWITCHBOARD build for NRFB must not go on any of them. One with hardware V1.0 that came with NRF V0.26 needs a build of
its own even for plain Open UV-5R Mini (`make ufw-nrfhw10 ENABLE_SWAP_PTT=1`, see its
[notes](https://github.com/MegaTheLEGEND/Open-UV5R-Mini#readme)). We have not built or tried SWITCHBOARD for any NRF radio.

## Building it

```
git clone https://github.com/MegaTheLEGEND/Open-UV5R-Mini
cd Open-UV5R-Mini
git checkout v1.0.29b
git apply ../uv5r-mini-tomfoolery/firmware/SWITCHBOARD-17-1.0.29b.patch
make nrfb FW_BUILD=1.0.29b-SWITCHBOARD-17
```

For the beta, write 20 instead of 17 in the last two lines. Keep the file you flash: to update over Bluetooth or the cable without a full
flash, the web page first wants the `firmware.bin` the radio runs now, then the new one, and sends only what differs.

The tools it needs are in the project's [BUILDING.md](https://github.com/MegaTheLEGEND/Open-UV5R-Mini/blob/main/docs/BUILDING.md).
Use `make nrfb`. Plain `make` builds the NRF image, which has the same size and must not go into an NRFB radio. There are no ready-made
images here, so that nobody flashes the wrong one.

## The list of places

`assets/places.txt`, and `src/app/places_data.inc` made from it, hold 4,015 US counties and marine zones and 84 alert names. They are
drawn in part from the list in [EAS2Text](https://github.com/A-c0rN/EAS2Text) 0.1.12, which is under the Open Database License, so these
two files are available under the [Open Database License 1.0](../licenses/ODbL-1.0.txt). An image built from the patch contains this
database. The rest of the patch is under the [license](../LICENSE.md) of this repository.
