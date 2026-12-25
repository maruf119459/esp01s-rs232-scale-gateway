# ESP-01S RS232 Scale Gateway

Wi-Fi gateway for legacy RS232 weighing scales, built on an ESP-01S (ESP8266). One scale is served at the same time to up to three Telnet clients, an HTTP/JSON interface (`GET /weight`) and a web dashboard (`GET /`). A writability gate keeps a stalled TCP client from blocking the acquisition loop.

Video of the live test on an Adam GFK 150 bench scale: https://youtube.com/shorts/V9UFD3sWTYo

## Folders
| Path | Content |
|---|---|
| `firmware/` | Arduino sketch, version V7-8266 |
| `scripts/test_parser.py` | Compiles the parser and framer from the sketch with g++ and runs 19 unit tests |
| `scripts/emulate_stall.py` | PC emulation of the stalled-client test |
| `scripts/measure_gateway.py` | Latency, Wi-Fi recovery and stall measurements against a real gateway |
| `results/emulation_results_linux.json` | Emulation results reported in the paper |
| `results/emulation_rerun_windows.json` | Independent re-run with `emulate_stall.py` on Windows 11 |
| `hardware/` | Schematic, PCB generator, Gerber and drill files |

## Build
Arduino IDE, ESP8266 core 3.1.2, WiFiManager 2.0.17. Board: *Generic ESP8266 Module*, flash size *1MB (FS:none)*, 80 MHz.
Compiled size: 386,927 bytes of flash (sum of the code and data segments), 32,276 bytes of static RAM (40 %).

Change `PORTAL_PASSWORD` before you use the gateway. The Telnet and HTTP interfaces have no login or encryption, so keep it on a private network.

## Emulation results (byte loss with one stalled client, 60 s)
| Baud | Gate on | Gate off, Linux | Gate off, Windows re-run |
|---|---|---|---|
| 2400 | 0 % | 88.0 % | 82.5 % |
| 4800 | 0 % | 93.7 % | 90.5 % |
| 9600 | 0 % | 96.8 % | 95.1 % |

These are PC emulations, not measurements on the ESP-01S.

## Hardware status
The live test used a hand-wired perfboard and an earlier firmware build. **The PCB (rev 2) has not been fabricated or tested.** `check_pcb.py` found no open nets or shorts and a clearance of at least 0.29 mm in the Gerber files. Before you order it, print it 1:1 and compare the pin order of your ESP-01S, AMS1117 and MAX3232 modules.

    cd hardware && python make_pcb.py gerber && python check_pcb.py gerber
