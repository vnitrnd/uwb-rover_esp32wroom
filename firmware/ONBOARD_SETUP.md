# UWB Rover v2.0: everything on the rover, no PC server, no IP addresses

The PC server is gone. The rover's ESP32 (WROVER) now does all of it: UWB ranging, position, navigation, the motors **and the web page**.
Any laptop or phone on the same Wi-Fi opens the dashboard at:

> ## http://uwb-rover.local

There is no IP address to look up or type into a sketch, and no Node.js or firewall settings.

---

## 1. What changed and what did not

| | Before (v1.11) | Now (v2.0) |
|---|---|---|
| Web page, positioning, navigation | Node.js server on the PC | On the rover's ESP32 |
| How you open the page | `http://localhost:3000` on that PC | `http://uwb-rover.local` on **any** device on the Wi-Fi |
| `SERVER_IP` in the sketches | Had to match the PC | **Not used any more** |
| Drive commands | PC → Wi-Fi → rover (could drop out) | Inside the ESP32 (no Wi-Fi in between) |
| Anchor sketch | v1.11 | **Unchanged**: A0 finds the rover by itself |
| Motors, gyro, wiring check, serial tests | v1.11 | **Unchanged** |
| Navigation behaviour | navigation.js | Same logic in C++ (rover_nav.cpp), checked decision by decision against the JavaScript |
| Rover settings, anchor layout | Files on the PC | Saved in the ESP32 flash (kept after power-off) |
| Session log | `server/logs/` on the PC | On the rover: page → **Display → Download the session log** |

How A0 finds the rover without an IP: every 2 s the rover broadcasts `{"srv":1}` on the Wi-Fi. A0 has always listened for this, so it learns the rover's address and sends its anchor layout there. Nothing to set.

---

## 2. Files

```
rover_onboard/
  UWB_Rover_OnBoard/              <- open UWB_Rover_OnBoard.ino in the Arduino IDE (all files below open as tabs)
    UWB_Rover_OnBoard.ino         the rover sketch (ranging, gyro, motors) - your v1.11 sketch minus the PC link
    rover_config.h                <- THE FILE YOU EDIT: Wi-Fi name and password, rover name, antenna heights
    rover_server.cpp / .h         Wi-Fi, uwb-rover.local, web page, WebSocket, anchor A0, flash memory, log
    rover_core.cpp / .h           the server logic (was server.js)
    rover_nav.cpp / .h            the navigation (was navigation.js)
    rover_pos.h                   the position solver and range filter (was positioning.js)
    index_html.h                  the web page, compressed (GENERATED - do not edit)
    page/index.html               the web page source
    page/make_page_header.py      turns page/index.html into index_html.h
  ONBOARD_SETUP.md                this guide
```

The anchor sketch (`anchor_p2p_calibration`) and `RoverWiringTest` are the same as in v1.11.

---

## 3. One-time set-up of the Arduino IDE

### 3.1 Arduino IDE and the ESP32 boards
1. Install **Arduino IDE 2** from arduino.cc (if not already).
2. **File → Preferences → Additional boards manager URLs**: add
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. **Tools → Board → Boards Manager**, search **esp32**, install **"esp32 by Espressif Systems"**, version **3.x** (3.0.7 or newer).

### 3.2 Libraries
1. **Makerfabs DW3000**: the same as before (the `Dw3000` folder in `Documents/Arduino/libraries`). Nothing new to do.
2. **Sketch → Include Library → Manage Libraries**, search **ESPAsyncWebServer**, install **"ESP Async WebServer" by ESP32Async**.
   If it asks to install **"Async TCP" (by ESP32Async)** as well, click **Install all**. Otherwise search **Async TCP** and install the one **by ESP32Async**.

> **Important:** use the **ESP32Async** versions. Older copies called "ESPAsyncWebServer" / "AsyncTCP" by *me-no-dev*
> (often downloaded as ZIPs years ago) do not work with ESP32 core 3.x. If you have them in `Documents/Arduino/libraries`,
> delete those folders first. The version tested with this sketch is ESP Async WebServer 3.12.1 with Async TCP 4.0.0.

---

## 4. Upload the rover firmware, step by step

1. **Open** `rover_onboard/UWB_Rover_OnBoard/UWB_Rover_OnBoard.ino`. The other files appear as tabs; keep them all in the same folder.
2. **Edit `rover_config.h`** (tab at the top):
   ```cpp
   #define WIFI_SSID       "your-wifi"      // the SAME Wi-Fi that anchor A0 uses
   #define WIFI_PASS       "your-password"
   #define ROVER_HOSTNAME  "uwb-rover"    // -> http://uwb-rover.local
   ```
   Leave the heights at 1.319 m / 0.245 m unless your anchors or tag are mounted at different heights.
3. **Pins and motor settings**: the `.ino` has the same pin numbers and settings as v1.11 (GPIO 32/33/25 left, 14/13/26 right, MPU-6050 on 21/22). If you ever changed `LEFT_DIR`, `RIGHT_DIR`, `SWAP_SIDES` or `YAW_SCALE` in your old sketch, copy the same values into this one.
4. **Tools menu**, set exactly:

   | Setting | Value |
   |---|---|
   | Board | **ESP32 Wrover Module** (esp32 → ESP32 Wrover Module) |
   | Partition Scheme | **Huge APP (3MB No OTA/1MB SPIFFS)** |
   | Upload Speed | 921600 (use 115200 if the upload fails) |
   | Flash Frequency | 80 MHz |
   | Port | The COM port of the rover's board |

   "ESP32 Wrover Module" switches the PSRAM on; the rover keeps its session log there.
5. **Connect** the rover's ESP32 by USB. Switch the motor battery **off** or lift the wheels.
6. **Upload** (→ arrow). It takes about one minute, because the program is about 1.2 MB.
   If it stops at `Connecting........_____`, hold the **BOOT** button on the board until the upload starts.
7. **Tools → Serial Monitor**, 115200 baud. After a reset you should see:
   ```
   Session log: 1024 kB in PSRAM
   WiFi: connecting to your-wifi.... connected
   ====================================================
     Open the page:  http://uwb-rover.local
     (or http://192.168.0.57  if .local does not open)
   ====================================================
   ```
   The serial test commands still work (`t90`, `q`, `g3`, `y`, `w`, `c`/`p`, `s`).

---

## 5. Anchors

**Nothing to change.** Keep the v1.11 anchor sketch on all four anchors. Only A0 needs Wi-Fi, and it must be the **same network** as the rover (its `WIFI_SSID`/`WIFI_PASS` in the anchor sketch). Its `SERVER_IP` line no longer matters, because A0 takes the rover's address from the rover's announcement.

---

## 6. Every-day use

1. Place the anchors (A0 origin, A1 along +X, A2 and A3 on the +Y side), all about 1.3 m high.
2. Switch on **A1, A2, A3**, then **A0**.
3. Place the rover **at least 1 m from every anchor, facing A1**. Switch it on and keep it still for 2 s.
4. On a laptop or phone on the same Wi-Fi, open **http://uwb-rover.local**. Bookmark it; it never changes.
5. The page shows "Auto-calibration in Process" for 1–2 minutes (the anchors measure each other), then the map.
6. Click a target, or hold the arrow keys to drive by hand.

Several devices can open the page at the same time. The rover keeps navigating even if every page is closed.

---

## 7. If `uwb-rover.local` does not open

| Situation | What to do |
|---|---|
| **Android phone** | Most Android browsers do not resolve `.local` names. Use the address printed in the Serial Monitor (`http://192.168.x.x`), or make it permanent with a DHCP reservation (next row). |
| You want a fixed address anyway | In the router's settings, **DHCP reservation / static lease**: bind the rover's MAC address to one IP. That IP then never changes. |
| Windows 10/11 laptop | `.local` works in current Chrome / Edge. If it does not: install Apple's **Bonjour Print Services** (free), or use the printed IP. |
| Guest / campus Wi-Fi | Some networks block devices from seeing each other ("client isolation"). Then nothing works between rover, A0 and laptop: use a simple router or a phone hotspot. |
| Two rovers on one Wi-Fi | Give each a different `ROVER_HOSTNAME` (e.g. `uwb-rover-2`). |

---

## 8. Changing the web page later

1. Edit `page/index.html`.
2. Run `python make_page_header.py` in the `page` folder. It rewrites `index_html.h`.
3. Upload the sketch again.

---

## 9. Troubleshooting

| Problem | Cause / fix |
|---|---|
| `AsyncTCP.h: No such file` / `ESPAsyncWebServer.h: No such file` | Library not installed: step 3.2 |
| Errors inside `AsyncWebSocket.cpp` or similar | Old me-no-dev library versions: delete them, install the ESP32Async ones |
| `Sketch too big` | Partition Scheme not set: **Huge APP (3MB No OTA/1MB SPIFFS)** |
| `Session log: 32 kB in RAM (PSRAM not found...)` | Board is not "ESP32 Wrover Module" (or PSRAM is disabled). Everything works; the log is just shorter. |
| `WiFi: ... not yet` | Wrong `WIFI_SSID`/`WIFI_PASS` in `rover_config.h`, or the rover is out of range. It keeps retrying every 5 s. |
| Page says "A0 was not heard within 30 s" | A0 is off or on another Wi-Fi. The saved layout is used. Switch A0 on, then press **Auto-calibrate anchors**. |
| Page opens, but "Rover offline" | No UWB ranging: A0 is off or calibrating (no beacon), or the tag is not synced. Check the Serial Monitor. |
| Rover restarts when the motors start | Power (brownout): ESP32 on the 5 V buck converter, charged battery. The page lists it under errors after the restart. |
| Turned the wrong way / wiring finding | Same as before: run `RoverWiringTest`, fix `LEFT_DIR` / `RIGHT_DIR` / `SWAP_SIDES` |

---

## 10. Going back to the PC server

The v1.11 files are untouched: the old tag sketch plus `node server.js` still work, if you ever need them.

---

## 11. How it was checked

- **Navigation:** the C++ navigation was fed the same inputs as the original JavaScript in 18 recorded simulated runs (normal trips, wrong start heading, position and gyro dropouts, a tag restart, a cancelled target, targets outside the anchor area): 17,600 decisions compared, **0 differences**.
- **Position solver:** 4,000 cases compared with positioning.js, including outliers, missing anchors and straight-line anchors: **0 differences**.
- **Server logic with the real web page:** the C++ core ran behind the real page in Chrome, with a simulated A0 and rover. Checked: start-up re-calibration, a trip ending in "Arrived", arrow-key driving, saving the speed, the Auto-calibrate button and saving the anchors.
- **Firmware:** compiled for "ESP32 Wrover Module" (core 3.0.7, Huge APP): 1.2 MB of 3 MB flash (38 %), 15 % RAM.
- **Not yet tested:** running on your hardware. Please check the Serial Monitor output and the first trips.
