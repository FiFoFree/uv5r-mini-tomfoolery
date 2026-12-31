# SWITCHBOARD

A modified firmware for the UV-5R Mini. **Based on [Open UV-5R Mini](https://github.com/MegaTheLEGEND/Open-UV5R-Mini)** 1.0.29b by
MegaTheLEGEND and contributors. `SWITCHBOARD-14-1.0.29b.patch` holds all our changes to its source.

> **NRFB radios only.** Never put it on an NRF radio. Flashing can leave a radio that doesn't start, and getting it back can mean opening
> the case. Make a [backup](https://github.com/MegaTheLEGEND/Open-UV5R-Mini/blob/main/docs/DUMP.md) first. An NRFB radio that shipped with
> V0.05 must not be sent the stock file for V0.04, see the
> [notes](https://github.com/MegaTheLEGEND/Open-UV5R-Mini#readme). No warranty: you flash it at your own risk.

Build 14 itself has only run in an emulator. The build before it, which differs in one fix, passed most of its test steps on one NRFB radio.

| What | Where in the menu (SYSTEM) | Tried |
| --- | --- | --- |
| Up to three apps running in the background, with icons in the top bar | none | the build before, on a radio |
| Pairing with other Bluetooth devices, for MESH LINK | none | on a radio |
| Time and place shared between apps | none | on a radio |
| Messages between apps | none | on a radio |
| A light for new messages | NEWS LIGHT | on a radio |
| A squelch that lets scratchy signals in | SQUELCH TYPE: NEW or STOCK | an earlier version on a radio |
| Even loudness between stations, quieter pager tones | AUTO VOLUME, PAGER TONES | PC and emulator |
| Less hiss between words | HISS CUT, off at first | PC and emulator |
| A sound for each key | KEY SOUND | PC and emulator |
| Key beeps that no longer shrink or scratch | always on | the first fixes, on a radio |

Settings it adds are kept in spare places. Another firmware may read them differently, so check your settings after changing back.

## Building it

```
git clone https://github.com/MegaTheLEGEND/Open-UV5R-Mini
cd Open-UV5R-Mini
git checkout v1.0.29b
git apply ../uv5r-mini-tomfoolery/firmware/SWITCHBOARD-14-1.0.29b.patch
make nrfb FW_BUILD=1.0.29b-SWITCHBOARD-14
```

The tools it needs are in the project's [BUILDING.md](https://github.com/MegaTheLEGEND/Open-UV5R-Mini/blob/main/docs/BUILDING.md).
Use `make nrfb`. Plain `make` builds the NRF image, which has the same size and must not go into an NRFB radio. There are no ready-made
images here, so that nobody flashes the wrong one.
