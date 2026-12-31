# SWITCHBOARD

A modified firmware for the UV-5R Mini. **Based on [Open UV-5R Mini](https://github.com/MegaTheLEGEND/Open-UV5R-Mini)** 1.0.29b by
MegaTheLEGEND and contributors. `SWITCHBOARD-15-1.0.29b.patch` holds all our changes to its source.

> **NRFB radios only.** Never put it on an NRF radio. Flashing can leave a radio that doesn't start, and getting it back can mean opening
> the case. Make a [backup](https://github.com/MegaTheLEGEND/Open-UV5R-Mini/blob/main/docs/DUMP.md) first. An NRFB radio that shipped with
> V0.05 must not be sent the stock file for V0.04, see the
> [notes](https://github.com/MegaTheLEGEND/Open-UV5R-Mini#readme). No warranty: you flash it at your own risk.

This is build 15. It has only run on a PC and in an emulator so far. An earlier build, 13, passed most of its test steps on one NRFB radio;
14 fixed the start of background apps, and 15 adds the county and alert lists.

| What | Where in the menu (SYSTEM) | Tried |
| --- | --- | --- |
| Up to three apps running in the background, with icons in the top bar | none | build 13, on a radio |
| Pairing with other Bluetooth devices, for MESH LINK | none | on a radio |
| Time and place shared between apps | none | on a radio |
| Messages between apps | none | on a radio |
| US counties, marine zones and weather alerts by name, and a page to choose up to nine of your own | `*` in WX WATCH and SAME DECODER | PC and emulator |
| Knowing a weather alert that was already heard | none | PC and emulator |
| A light for new messages | NEWS LIGHT | on a radio |
| A squelch that lets scratchy signals in | SQUELCH TYPE: NEW or STOCK | an earlier version on a radio |
| Even loudness between stations, quieter pager tones | AUTO VOLUME, PAGER TONES | PC and emulator |
| Less hiss between words | HISS CUT, off at first | PC and emulator |
| A sound for each key | KEY SOUND | PC and emulator |
| Key beeps that no longer shrink or scratch | always on | the first fixes, on a radio |

The lists take room: about 6.8 KB of the space for the firmware is left.

Settings it adds are kept in spare places. Another firmware may read them differently, so check your settings after changing back.

**NRF radios:** a SWITCHBOARD build for NRFB must not go on any of them. One with hardware V1.0 that came with NRF V0.26 needs a build of
its own even for plain Open UV-5R Mini (`make ufw-nrfhw10 ENABLE_SWAP_PTT=1`, see its
[notes](https://github.com/MegaTheLEGEND/Open-UV5R-Mini#readme)). We have not built or tried SWITCHBOARD for any NRF radio.

## Building it

```
git clone https://github.com/MegaTheLEGEND/Open-UV5R-Mini
cd Open-UV5R-Mini
git checkout v1.0.29b
git apply ../uv5r-mini-tomfoolery/firmware/SWITCHBOARD-15-1.0.29b.patch
make nrfb FW_BUILD=1.0.29b-SWITCHBOARD-15
```

The tools it needs are in the project's [BUILDING.md](https://github.com/MegaTheLEGEND/Open-UV5R-Mini/blob/main/docs/BUILDING.md).
Use `make nrfb`. Plain `make` builds the NRF image, which has the same size and must not go into an NRFB radio. There are no ready-made
images here, so that nobody flashes the wrong one.

## The list of places

`assets/places.txt`, and `src/app/places_data.inc` made from it, hold 4,015 US counties and marine zones and 84 alert names. They are
drawn in part from the list in [EAS2Text](https://github.com/A-c0rN/EAS2Text) 0.1.12, which is under the Open Database License, so these
two files are available under the [Open Database License 1.0](../licenses/ODbL-1.0.txt). An image built from the patch contains this
database. The rest of the patch is under the [license](../LICENSE.md) of this repository.
