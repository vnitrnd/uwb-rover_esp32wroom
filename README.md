<h1 align="center">UWB Rover</h1>
<p align="center"><b>GPS-less navigation for underground mines.</b><br>
Click a point on a web page and a rover finds its own position with ultra-wideband radio, drives there and stops within 20&nbsp;cm.</p>

<p align="center">
  <a href="https://vnitrnd.github.io/uwb-rover_esp32wrover/"><img alt="Documentation website" src="https://img.shields.io/badge/docs-live%20website-0f6b4a"></a>
  <img alt="ESP32-WROVER" src="https://img.shields.io/badge/ESP32-WROVER-1f2d3d">
  <img alt="Qorvo DW3000 UWB" src="https://img.shields.io/badge/UWB-Qorvo%20DW3000-e69500">
  <img alt="MIT licence" src="https://img.shields.io/badge/code-MIT-blue">
</p>

<p align="center">
  <a href="https://vnitrnd.github.io/uwb-rover_esp32wrover/">
    <img src="assets/img/rover_demo.gif" alt="Animation of the project website: the simulated rover turns, drives straight and stops at each point that is clicked on the plan" width="720">
  </a>
  <br><sub>The interactive plan on the project website: click anywhere and the rover measures, turns, drives and stops.
  <a href="https://vnitrnd.github.io/uwb-rover_esp32wrover/">Try it live</a>.</sub>
</p>

## What it is

Underground, there is no GPS. This project uses **four self-surveying UWB anchors** placed around the work area and **one ESP32-WROVER on the rover**.
The anchors measure the distances between each other and work out their own layout, so no survey or tape measure is needed. The rover then measures its
distance to every anchor, computes its position, and drives to any point you click. The ESP32 does the positioning, navigation and motor control, and
**serves the dashboard itself** at `http://uwb-rover.local`: no PC, no server, no IP address to type.

**Documentation and live demo:** https://vnitrnd.github.io/uwb-rover_esp32wrover/

![The rover](assets/img/rover_side.jpg)

## Highlights

- **Self-surveying anchors:** they measure each other and compute their own layout in one to two minutes.
- **Everything on one ESP32-WROVER:** positioning, navigation, motor control and the web dashboard.
- **3-D trilateration and a motion-aware Kalman filter:** smooth positions without the lag that causes overshoot.
- **Any start direction:** the rover learns its heading from a short straight run or while you drive it by hand.
- **Stops where you clicked:** turns on the spot, drives straight and stops inside a 20 cm circle; small errors get one slow straight correction.
- **Safe power:** 12 V Li-ion pack with a 3S BMS, 5 A fuse and main switch.

## Measured on the real rover

| Quantity | Result |
|---|---|
| Positions per second | 5.5 |
| Anchor replies | 92 to 100 % per anchor |
| Position noise, standing | median 0.2 cm step to step |
| Turn accuracy | mean 1.7°, 90 % within 3° |
| Final distance to target (7 trips) | mean 8.6 cm |

## Quick start

1. Install **Arduino IDE 2** with **esp32 by Espressif Systems 3.x**, the Makerfabs `Dw3000` library, and **ESP Async WebServer** + **Async TCP** by ESP32Async.
2. Fill in your Wi-Fi with the settings generator on the
   [Getting started](https://vnitrnd.github.io/uwb-rover_esp32wrover/getting-started.html#settings) page.
3. Flash the four anchors (`ANCHOR_ID` 0xA0 to 0xA3) and the rover (board **ESP32 Wrover Module**, partition **Huge APP**).
4. Place the anchors at the corners of the area, switch on A1 to A3, then A0, then the rover.
5. Open `http://uwb-rover.local`, wait for the calibration and click a target.

Full instructions, wiring with the BMS, and a troubleshooting FAQ are on the
[documentation site](https://vnitrnd.github.io/uwb-rover_esp32wrover/).

## Hardware

5 × ESP32 UWB DW3000 boards (4 anchors and 1 rover), MPU-6050 gyro, 2 × L298N motor drivers, 4 × BO motors, 12 V 6400 mAh Li-ion pack with 3S BMS.
UWB channel 5 (6.5 GHz), 6.8 Mb/s, IEEE 802.15.4z.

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

## Team

IoT Minor Project, Department of Electronics and Communication Engineering, Visvesvaraya National Institute of Technology (VNIT), Nagpur.

- Chirag Patel
- Srijan Kashyap
- Guide: Prof. A. Bhurane

## License

- Firmware and website code: MIT (see `LICENSE`)
- Circuit and wiring designs: CERN Open Hardware Licence v2, Permissive (CERN-OHL-P)
- Documentation, report and images: CC BY 4.0
- Fonts in `assets/fonts`: SIL Open Font License 1.1 (licence texts included)
