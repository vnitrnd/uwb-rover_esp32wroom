<h1 align="center">UWB-Based Autonomous Navigation Rover for Underground Mines</h1>

<p align="center"><b>No GPS. No survey. Click a point on a web page and the rover finds its own position with ultra-wideband radio, drives there and stops within 20&nbsp;cm.</b></p>

<p align="center">
  <a href="https://vnitrnd.github.io/uwb-rover_esp32wrover/"><img alt="Documentation website" src="https://img.shields.io/badge/docs-live%20website-0f6b4a"></a>
  <img alt="ESP32-WROVER" src="https://img.shields.io/badge/ESP32-WROVER-1f2d3d">
  <img alt="Qorvo DW3000 UWB" src="https://img.shields.io/badge/UWB-Qorvo%20DW3000-e69500">
  <img alt="IEEE 802.15.4z" src="https://img.shields.io/badge/radio-IEEE%20802.15.4z-5b6b78">
  <img alt="MIT licence" src="https://img.shields.io/badge/code-MIT-blue">
</p>

<p align="center">
  <a href="https://vnitrnd.github.io/uwb-rover_esp32wrover/">
    <img src="assets1/img/rover_demo.gif" alt="Animation of the project website: the simulated rover turns, drives straight and stops at each point clicked on the plan" width="760">
  </a>
  <br><sub>The interactive plan on the project website. Click anywhere and the rover measures, turns, drives and stops. <a href="https://vnitrnd.github.io/uwb-rover_esp32wrover/">Try it live</a>.</sub>
</p>

## The idea in 30 seconds

Underground there is no GPS, and walls, rock and corridors reflect ordinary radio signals. **Ultra-wideband (UWB)** radio sends pulses about 2 ns long, so the
direct signal can be told apart from its reflections and the distance measured to within centimetres.

Four **anchors** stand on tripods around the work area. They measure the distances between each other and work out their own layout in one to two minutes.
The **rover** carries one ESP32-WROVER with a UWB radio. It measures its distance to all four anchors about 5.5 times a second, computes where it is, and
drives to any point you click in a web page that **the rover serves itself** (`http://uwb-rover.local`). No PC, no server, no IP address.

## How it works

<p align="center"><img src="assets1/img/how_it_works.svg" alt="Animated explanation: the rover polls four anchors, gets four replies, solves its position, turns to face the target, drives straight and stops" width="860"></p>

1. **Ranging.** The rover broadcasts one poll; anchors A0 to A3 reply after 2, 7, 12 and 17 ms. Each round trip gives a distance (time of flight × speed of light),
   with the anchor's clock error measured and removed.
2. **Position.** A 3-D solver turns the four distances into a position, and a motion-aware **Kalman filter** removes jitter without the lag that makes a rover overshoot.
3. **Heading.** An MPU-6050 gyro (200 Hz, Mahony filter) gives the turn rate. The rover learns its direction on the map from a short straight run, so it can start facing any way.
4. **Navigation.** Measure, turn on the spot, drive straight while holding the heading, slow down in the last 1.5 m, stop inside a 20 cm circle. A small error gets one slow straight correction.

```mermaid
flowchart LR
  ANC["Anchors A0 to A3<br/>ESP32 + DW3000, on tripods"] -- "UWB two-way ranging<br/>5.5 times per second" --> TAG
  subgraph ROVER["Rover: one ESP32-WROVER"]
    TAG["DW3000 tag<br/>four distances"] --> SOLVE["3-D solver<br/>+ Kalman filter"]
    GYRO["MPU-6050 gyro<br/>200 Hz"] --> HEAD["Heading<br/>Mahony filter"]
    SOLVE --> NAV["Navigation, 10 Hz<br/>measure, align, drive, stop"]
    HEAD --> NAV
    NAV --> MOT["Motor control, 100 Hz<br/>2 x L298N, 4 motors"]
    NAV --> WEB["Web server<br/>+ WebSocket"]
  end
  WEB <--> BR["Browser dashboard<br/>click a target, watch the trip"]
```

## What makes it different

- **Self-surveying anchors.** No tape measure: move them, press one button, and they recompute the layout.
- **Everything on one ESP32-WROVER.** Positioning, navigation, motor control and the dashboard all run on the rover.
- **Any start direction.** The heading is learned from the rover's own UWB track.
- **Keeps going through dropouts.** Short gyro and radio gaps are bridged; a low battery is reported before it causes trouble.
- **Open hardware and software.** Off-the-shelf parts only, no custom circuit board.

## Hardware

One system is **five identical ESP32 UWB DW3000 boards** (four anchors and the rover tag), a four-wheel skid-steer chassis and a protected 12 V battery.

| Part | Qty | Role |
|---|---|---|
| Makerfabs ESP32 UWB DW3000 board | 5 | 4 anchors and the rover tag (WROVER version on the rover) |
| MPU-6050 (GY-521) | 1 | Gyro for heading and turn rate |
| L298N motor driver | 2 | Front and rear, four BO motors with 65 mm wheels |
| 12 V Li-ion pack, 6400 mAh, 3S BMS | 1 | Protected supply with 5 A fuse, main switch and 5 V buck converter |

Anchors are powered from 5 V USB and sit about 1.3 m high. The full bill of materials, specifications and a tick-off wiring checklist are on the
[Hardware](https://vnitrnd.github.io/uwb-rover_esp32wrover/hardware.html) and
[Wiring](https://vnitrnd.github.io/uwb-rover_esp32wrover/wiring.html) pages.

<table>
  <tr>
    <td width="33%"><img src="assets1/img/rover_side.jpg" alt="The four-wheel rover with its ESP32 UWB board and motor drivers"><br><sub>The rover</sub></td>
    <td width="33%"><img src="assets1/img/anchor.jpg" alt="A UWB anchor board and power bank on a tripod"><br><sub>An anchor on a tripod</sub></td>
    <td width="33%"><img src="assets1/img/test_area.jpg" alt="A corridor with four tripods carrying the anchors and the rover between them"><br><sub>The test area: four anchors, one rover</sub></td>
  </tr>
</table>

<details>
<summary><b>Circuit diagram with the battery management system (BMS)</b></summary>
<p align="center"><img src="downloads/UWB_Rover_Circuit_Diagram_BMS.png" alt="Complete circuit of the rover: 3S battery, BMS, fuse, switch, buck converter, ESP32 board, two L298N drivers, gyro and motors" width="560"></p>
</details>

## The dashboard

The rover serves a web page that shows the anchors, the rover and the distance to each anchor, and lets you click a target or drive by hand with the arrow keys.
It also reports calibration, errors and battery warnings, and can download a session log of every measurement and command.

<p align="center"><img src="assets1/img/dash_real_full.jpg" alt="The real dashboard during a test run with the anchor layout, rover and signal column" width="860"></p>

## Measured on the real rover

Two indoor test runs in a corridor (5.8 m × 2.7 m, anchors 1.3 m high): a 391 s run with 7 trips and a 19.5 minute run with 36 targets.

| Quantity | Result |
|---|---|
| Positions per second | 5.5 |
| Anchor replies | 92 to 100 % per anchor |
| Position noise, standing | median 0.2 cm step to step |
| Turn accuracy | mean 1.7°, 90 % within 3° |
| Final distance to target (7 trips) | mean 8.6 cm |
| Speed | 0.52 m/s at PWM 110, 0.92 m/s at PWM 130 |

**Limits to know about:** the positions are the rover's own UWB estimates, not an independent reference. The corridor resembles a mine gallery's reflections
but not its rock, dust or distances. Targets outside the anchor area end further away, because the distance circles cross at shallow angles.
Details: [Measured performance](https://vnitrnd.github.io/uwb-rover_esp32wrover/results.html).

## Quick start

1. Install **Arduino IDE 2** with **esp32 by Espressif Systems 3.x**, the Makerfabs `Dw3000` library, and **ESP Async WebServer** + **Async TCP** by ESP32Async.
2. Fill in your Wi-Fi with the settings generator on the
   [Getting started](https://vnitrnd.github.io/uwb-rover_esp32wrover/getting-started.html#settings) page.
3. Flash the four anchors (`ANCHOR_ID` 0xA0 to 0xA3) and the rover (board **ESP32 Wrover Module**, partition **Huge APP**).
4. Place the anchors at the corners of the area, all at the same height. Switch on A1 to A3, then A0, then the rover.
5. Open `http://uwb-rover.local`, wait for the calibration and click a target. (Android browsers may need the IP address from the Serial Monitor.)

## Repository layout

```
index.html, *.html      the documentation website (GitHub Pages serves it from the repository root)
assets1/                 styles, scripts, fonts, images, figures and the demo animations
downloads/              firmware ZIP, project report, wiring guide, circuit diagram
firmware/               the firmware source
  UWB_Rover_OnBoard/        rover: settings in rover_config.h
  anchor_p2p_calibration/   all four anchors (set ANCHOR_ID)
  RoverWiringTest/          motor and gyro test
  ONBOARD_SETUP.md, WIRING.md
```

## Documentation

| Page | What it covers |
|---|---|
| [Get started](https://vnitrnd.github.io/uwb-rover_esp32wrover/getting-started.html) | Libraries, settings generator, flashing, anchor placement, first trip |
| [Hardware](https://vnitrnd.github.io/uwb-rover_esp32wrover/hardware.html) | Features, specifications, bill of materials |
| [Wiring](https://vnitrnd.github.io/uwb-rover_esp32wrover/wiring.html) | Circuit, connection explorer, BMS and power |
| [How it works](https://vnitrnd.github.io/uwb-rover_esp32wrover/how-it-works.html) | UWB, two-way ranging, calibration, filter, heading, navigation |
| [Dashboard](https://vnitrnd.github.io/uwb-rover_esp32wrover/dashboard.html) | Using the web page and reading the logs |
| [Results](https://vnitrnd.github.io/uwb-rover_esp32wrover/results.html) | Measurements and statistics |
| [FAQ](https://vnitrnd.github.io/uwb-rover_esp32wrover/faq.html) | What to do for each error |
| [Downloads](https://vnitrnd.github.io/uwb-rover_esp32wrover/downloads.html) | Firmware ZIP, report, wiring guide, circuit diagram |

## Team

IoT Minor Project, Department of Electronics and Communication Engineering, Visvesvaraya National Institute of Technology (VNIT), Nagpur.

- Guide:Dr. Ankit A. Bhurane 
- Chirag Patel
- Srijan Kashyap


## License

- Firmware and website code: MIT (see `LICENSE`)
- Circuit and wiring designs: CERN Open Hardware Licence v2, Permissive (CERN-OHL-P)
- Documentation, report and images: CC BY 4.0
- Fonts in `assets1/fonts`: SIL Open Font License 1.1 (licence texts included)
