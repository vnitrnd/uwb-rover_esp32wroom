# Rover wiring with battery management (BMS)

4WD rover: two L298N motor drivers (front + rear), Makerfabs ESP32 UWB DW3000 board (ESP32-WROVER) as UWB tag and
rover computer, MPU-6050 gyro, 12 V Li-ion pack (3S, 6400 mAh) **protected by a 3S BMS**, 5 A fuse, main switch,
buck converter for the 5 V supply. The complete circuit is in `UWB_Rover_Circuit_Diagram_BMS.pdf` (Figure 8.3 of
the report).

---

## 1. Parts for the power section

| Part | Specification |
|---|---|
| Battery | 12 V Li-ion pack, 3S (three cell groups in series), 6400 mAh |
| BMS | 3S Li-ion protection board **with balancing**, ≥ 10 A continuous (20 A class recommended) |
| Fuse F1 | 5 A blade or glass fuse with holder |
| Switch SW1 | toggle/rocker switch, ≥ 5 A DC |
| Charger | 12.6 V CC/CV Li-ion charger (3S), 1–2 A, with a DC socket on the rover |
| Buck converter | ≥ 2 A, set to 5.0 V; 470–1000 µF / 10 V capacitor at its output |
| Wire | power (battery → BMS → fuse → switch → drivers): 18–20 AWG; balance leads 22–24 AWG; signals 24–26 AWG |

> **Does the pack already have a protection board inside?** Many ready-made 12 V packs do. Then it already has a BMS
> and the external one is **not** needed: start at section 3 with the pack's + and − as P+ and P−. An external BMS
> is only for a pack without protection whose cell connections (B1, B2) you can reach. Ask the seller if unsure.

---

## 2. Battery → BMS

| Pack point | BMS pad | Meaning |
|---|---|---|
| pack negative (cell group 1 −) | **B−** | bottom of the stack |
| cell group 1 + / cell group 2 − | **B1** | first junction |
| cell group 2 + / cell group 3 − | **B2** | second junction |
| pack positive (cell group 3 +) | **B+** | top of the stack |

1. Measure every cell group with a multimeter: each must be **3.0–4.2 V**, all within about 0.1 V of each other.
   Charge a low group on its own first; do not connect a badly unbalanced pack.
2. Connect the taps **in this order: B−, B1, B2, B+**. Disconnect in the reverse order. A wrong order can destroy the
   BMS.
3. **Nothing except the pack is connected to B− or B+.** The rover is connected only to **P+ / P−**.
4. On most 3S boards the positive is not switched: **P+ is the same pad as B+** (or is marked "P+" next to it) and the
   protection works on the negative side. That is why **P− is the rover's ground** and B− must never be joined to the
   rover's ground.
5. Many BMS boards start switched off: connect the charger once to **activate** it. Then measure **11–12.6 V between
   P+ and P−**.
6. If the board has a separate charge pad (**C−**), connect the charger's negative to C− instead of P−.

---

## 3. Power path

```
 Cell groups ──► BMS  B−, B1, B2, B+                       (balance taps, section 2)

 BMS P+ ──┬── FUSE F1 5 A ── SWITCH SW1 ──┬──► REAR  L298N  +12V
          │                               ├──► FRONT L298N  +12V
          │                               └──► BUCK IN+
          │                                    BUCK OUT+ (5.0 V) ── J1 "ESP32 POWER" ──┬──► ESP32 board 5V/VIN
          │                                                                            └──► MPU-6050 VCC (recommended)
          └── CHARGE SOCKET + (12.6 V CC/CV charger, SW1 off while charging)

 BMS P− ──┬── CHARGE SOCKET −   (or C− on boards with a separate charge pad)
          ├──► REAR  L298N GND
          ├──► FRONT L298N GND
          ├──► BUCK IN− and OUT−
          ├──► ESP32 GND
          └──► MPU-6050 GND               (one common ground, joined at P−)
```

1. **Set the buck converter first, with nothing on its output:** turn its trimmer until the multimeter reads
   **5.0 V** (5.0–5.2 V). Only then connect the ESP32. Solder a 470–1000 µF / 10 V capacitor across its output, close
   to the ESP32.
2. Buck OUT+ goes to the ESP32 board's **5V / VIN pin, never to 3V3**.
3. **J1 "ESP32 POWER" jumper** in the 5 V wire: **open it whenever the USB cable is plugged in**, close it for driving on
   the battery. The grounds stay connected, so the motors still work from the battery during serial tests.
4. Keep each L298N's **5V-EN jumper ON** and leave the L298N **"5V" terminal unconnected**.
5. The fuse sits **directly after the BMS**, before the switch, so it also protects the wiring of the switch.
6. The charge socket is connected to P+/P− **before the fuse and the switch**, so the pack can be charged with SW1 off.

---

## 4. ESP32 → motor drivers

| ESP32 pin | Rear L298N | Front L298N | Function |
|---|---|---|---|
| GPIO 32 | IN1 | IN1 | left direction |
| GPIO 33 | IN2 | IN2 | left direction |
| GPIO 25 | ENA | ENA | left speed (PWM) |
| GPIO 14 | IN3 | IN3 | right direction |
| GPIO 13 | IN4 | IN4 | right direction |
| GPIO 26 | ENB | ENB | right speed (PWM) |
| GND | GND | GND | common ground (P−) |

* Every control pin goes to **both** drivers (the two drivers are wired in parallel).
* **Remove** the ENA and ENB jumper caps on both drivers (otherwise the motors run at full speed).
* A **10 kΩ resistor from GPIO 25 to GND and from GPIO 26 to GND** keeps the motors off while the ESP32 boots.
* The firmware also outputs the left direction on GPIO 2 (= IN1) and GPIO 15 (= IN2): if the left IN1/IN2 wires are
  on GPIO 2/15 instead of 32/33, it works the same.

## 5. Motors → drivers

| Driver | OUT1 / OUT2 | OUT3 / OUT4 |
|---|---|---|
| REAR L298N | rear-LEFT motor (RL) | rear-RIGHT motor (RR) |
| FRONT L298N | front-LEFT motor (FL) | front-RIGHT motor (FR) |

* Wire the front and rear motor of the **same side exactly alike**.
* Starting point: left motors red → OUT1, black → OUT2; right motors red → OUT4, black → OUT3 (mirror-image mounting).
  `RoverWiringTest` decides: swap the two wires of any wheel that turns backwards.
* A **100 nF ceramic capacitor** soldered across each motor's terminals; motor wires twisted in pairs.

## 6. MPU-6050 (gyro)

| MPU-6050 (GY-521) | Connect to |
|---|---|
| VCC | **+5 V after J1 (recommended)**; the first build used the ESP32's 3V3 |
| GND | GND |
| SDA | GPIO 21 |
| SCL | GPIO 22 |
| AD0 | GND (address 0x68) |

The GY-521 board has its own 3.3 V regulator, so 5 V on VCC is safe and keeps the gyro off the ESP32's 3.3 V rail.
Keep the four wires **under 15 cm**, twist SDA and SCL each with a GND wire, route them away from the motor wires and
drivers, and fix the board firmly.

**Do not connect anything to:** GPIO 4, 18, 19, 23, 27, 34 (UWB chip), 6–11 (flash), 1 and 3 (USB serial),
16 and 17 (PSRAM of the WROVER).

---

## 7. First power-up checklist

1. SW1 **off**, J1 **open**, wheels lifted.
2. BMS activated; **11–12.6 V** between P+ and P−.
3. SW1 on: **12 V** at both L298N +12V terminals, **5.0 V** at the buck output.
4. SW1 off, close J1, SW1 on: the ESP32 starts (LED, Serial Monitor at 115200 baud).
5. Upload `RoverWiringTest` (J1 open while USB is plugged in): `f` all wheels forward, `b` backward, `l` turns left
   (else `SWAP_SIDES 1`), `t90` / `t-90` on the floor end within a few degrees.
6. Upload `UWB_Rover_OnBoard`; the Serial Monitor prints `http://uwb-rover.local` and the IP address.

## 8. Charging and battery care

* Charge only with the **12.6 V CC/CV Li-ion charger**, through the charge socket, **SW1 off**, never unattended.
  Never use a plain 12 V adapter or a lead-acid charger, and never charge through the buck converter or a driver.
* Stop driving below about **9.9 V** (3.3 V per cell); the dashboard's "LOW BATTERY?" warning comes before the BMS
  cuts off at its under-voltage limit.
* If the rover switches off when the motors start, the BMS over-current protection or the fuse has tripped, or the
  pack is nearly empty: charge it (connecting the charger also resets most BMS boards) and check for a short circuit.
* Store the pack at about half charge (≈ 11.4 V) if it will not be used for weeks.

## 9. Anchors

Each anchor is its own ESP32 UWB board powered through USB from a 5 V supply that **does not switch off at low
current** (mains USB adapter, or a power bank with an always-on mode). Mount them at the same height (1.3 m), antennas
up. No BMS is needed for USB power banks; they have their own protection.
