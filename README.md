# UWB Rover: GPS-less navigation for underground mines

An open-source rover that finds its own position with **ultra-wideband (UWB) radio** and drives to any point you click on a
web page, without GPS. Four self-surveying anchors define the map; the rover's ESP32 does the positioning, the navigation, the
motor control **and serves the dashboard itself** at `http://uwb-rover.local`.

**Documentation:** https://vnitrnd.github.io/uwb-rover_esp32wrover/

![The rover](assets/img/rover_side.jpg)

## Highlights

- Anchors measure each other and compute their own layout: no survey, no tape measure.
- Everything on one ESP32-WROVER: positioning, navigation, motor control and the web dashboard. No PC, no IP addresses.
- 3-D trilateration and a motion-aware Kalman filter: smooth positions without lag.
- Any start direction: the rover learns its heading from a short straight run or while you drive it by hand.
- Turns on the spot, drives straight and stops within 20 cm; small errors get one slow straight correction.
- 12 V Li-ion pack protected by a 3S BMS, 5 A fuse and main switch.

## Measured

| Quantity | Result |
|---|---|
| Positions per second | 5.5 |
| Anchor replies | 92–100 % per anchor |
| Position noise, standing | median 0.2 cm step to step |
| Turn accuracy | mean 1.7°, 90 % within 3° |
| Final distance to target (7 trips) | mean 8.6 cm |

## Repository layout

```
index.html, *.html      the documentation website (GitHub Pages serves it from the repository root)
assets/                 styles, scripts, fonts, images and figures of the website
downloads/              firmware ZIP, project report, wiring guide, circuit diagram
firmware/               the firmware source
  UWB_Rover_OnBoard/        rover: settings in rover_config.h
  anchor_p2p_calibration/   all four anchors (set ANCHOR_ID)
  RoverWiringTest/          motor and gyro test
  ONBOARD_SETUP.md, WIRING.md
```

## Quick start

1. Arduino IDE 2 with **esp32 by Espressif Systems 3.x**, the Makerfabs `Dw3000` library, and **ESP Async WebServer** +
   **Async TCP** by ESP32Async.
2. Fill in your Wi-Fi with the settings generator on the
   [Getting started](https://vnitrnd.github.io/uwb-rover_esp32wrover/getting-started.html#settings) page.
3. Flash the four anchors (`ANCHOR_ID` 0xA0–0xA3) and the rover (board **ESP32 Wrover Module**, partition **Huge APP**).
4. Place the anchors at the corners of the area, switch on A1–A3, then A0, then the rover.
5. Open `http://uwb-rover.local`, wait for the calibration, click a target.

Full instructions, wiring with the BMS, and a troubleshooting FAQ are on the
[documentation site](https://vnitrnd.github.io/uwb-rover_esp32wrover/).

## Team

IoT Minor Project, Department of Electronics and Communication Engineering, Visvesvaraya National Institute of Technology,
Nagpur.
 Guide: Prof. Ankit Bhurane
- Chirag Patel
- Srijan Kashyap
  

## License

- Firmware and website code: MIT (see `LICENSE`)
- Circuit and wiring designs: CERN Open Hardware Licence v2, Permissive (CERN-OHL-P)
- Documentation, report and images: CC BY 4.0
- Fonts in `assets/fonts`: SIL Open Font License 1.1 (licence texts included)
