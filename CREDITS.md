# Credits

Everything here runs on **[Open UV-5R Mini](https://github.com/MegaTheLEGEND/Open-UV5R-Mini)** by MegaTheLEGEND and its contributors.
The apps are built with it and in part taken from it, and SWITCHBOARD, the patch in `firmware/`, changes its source.

| Where | What | From |
| --- | --- | --- |
| MINI SAT | the app it grew from | SAT 1.1 in [UV-5R-Mini-Apps](https://github.com/MegaTheLEGEND/UV-5R-Mini-Apps), itself after the Doppler firmware for the UV-K5 |
| SAME DECODER, WX WATCH, TONE OUT, TONE OUT 2RX, AUDIO SCOPE, HISS CUT | hearing the received sound without a wire | found by cvhviz in the [Bandit firmware](https://github.com/cvhviz/Open-UV5R-Mini); the way it is used here is OK1CDJ's, from the SSTV app in UV-5R-Mini-Apps (`sstv_dac.h`) |
| TONE OUT 2RX | tuning the second receiver, its narrow filter and its squelch: the method, and code made from theirs | [blowfang](https://github.com/baitisj/blowfang) by baitisj and contributors, [MIT License](licenses/blowfang-LICENSE.txt) |
| MESH LINK | parts of its Bluetooth code, about 6% of its lines, taken from there and changed | the BITCHAT app in [UV-5R-Mini-Apps](https://github.com/MegaTheLEGEND/UV-5R-Mini-Apps/tree/main/bitchat) (`link.cpp`, `bitchat.cpp`), under [its licence](licenses/UV-5R-Mini-Apps-LICENSE.md) |
| SWITCHBOARD | the names and codes of counties, marine zones and alerts | the US Census Bureau's 2020 list, and [EAS2Text](https://github.com/A-c0rN/EAS2Text) 0.1.12 by A-c0rN, [Open Database License 1.0](licenses/ODbL-1.0.txt) |
| SWITCHBOARD | the counties' center points | worked out from the borders in [us-atlas](https://github.com/topojson/us-atlas) 3.0.1 by Mike Bostock (ISC license), made from US Census Bureau data |
| SB HOME | its keys | SIMPLE HOME in UV-5R-Mini-Apps |
| SB HOME | the large digits, as small pictures made from Inter SemiBold | [Inter](https://github.com/rsms/inter), Copyright 2016 The Inter Project Authors, [SIL Open Font License 1.1](licenses/Inter-OFL.txt) |
| SB HOME | the 9x12 letters | Open UV-5R Mini |
| RX TEST, AUDIO BOOST, LEVELER | what some of the radio chip's registers mean | [bk48x9-knowledge-base](https://github.com/bastetfurry/bk48x9-knowledge-base) by bastetfurry |
| MESH LINK, MINI MESH | the Bluetooth services and message numbers, for talking to a node | worked out from [meshtastic/firmware](https://github.com/meshtastic/firmware) and [meshtastic/protobufs](https://github.com/meshtastic/protobufs) |
| ID SCANNER | reading MDC1200 | the MDC ID app in UV-5R-Mini-Apps |
| MINI SAT, `sat_update.py`, `radio_lists.py` | orbits | [CelesTrak](https://celestrak.org) |
| `radio_lists.py` | satellites' signals, fetched when you ask for them | [SatNOGS DB](https://db.satnogs.org), CC BY-SA 4.0 |
| `ao7_decode.py` | how to read the telemetry | AMSAT's preliminary calibration for AO-7 |
| MINI MESH | its colors | the dark scheme in [meshtastic/design](https://github.com/meshtastic/design) |

The code, patch and texts here were written with Claude (AI). The radio tests were done by hand.

## Meshtastic

Meshtastic® is a registered trademark of Meshtastic LLC. MESH LINK and MINI MESH are not affiliated with or endorsed by the
Meshtastic project. No warranty is provided - use at your own risk.
