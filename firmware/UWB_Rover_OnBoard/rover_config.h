// ============================================================================================================
// rover_config.h - THE ONLY SETTINGS YOU NORMALLY EDIT (Wi-Fi, the rover's name, antenna heights)
// ============================================================================================================
#pragma once

// ---- Wi-Fi: the same network as anchor A0 and as the laptop / phone that opens the page
#define WIFI_SSID          "your-wifi"    
#define WIFI_PASS          "your-password"

// ---- the rover's name on the network: open  http://uwb-rover.local  (no IP address needed)
//      letters, digits and '-' only. Change it if two rovers are on the same Wi-Fi.
#define ROVER_HOSTNAME     "uwb-rover"

// ---- heights of the antennas above the floor (metres), used for the 3-D position
#define ANCHOR_HEIGHT_M    1.319
#define TAG_HEIGHT_M       0.245

// ---- which way the rover faces when it is switched on
//   START_HEADING_KNOWN 0 (recommended): the rover may face ANY direction. It measures its heading itself:
//       * before its first trip it drives about 0.5 m STRAIGHT AHEAD and compares the gyro with the UWB track
//         (keep that space in front of it clear), or
//       * drive it straight by hand first (hold arrow up or down for about 2 s) - it learns the heading from that run.
//     After that, every straight leg keeps the heading accurate.
//   START_HEADING_KNOWN 1: it is always switched on facing START_HEADING_DEG (0 = towards A1): no measuring run.
#define START_HEADING_KNOWN        0
#define START_HEADING_DEG          0
// ---- keep the heading over an ESP32 restart (brownout / crash while running), so it need not be measured again
#define KEEP_HEADING_OVER_RESTART  1

// ---- where the tag (UWB antenna) sits relative to the rover's turning centre, metres (forward, left). 0, 0 = above it
#define TAG_OFFSET_X_M     0.0
#define TAG_OFFSET_Y_M     0.0

// ---- anchor layout: 1 = anchor A0 measures and sends it (auto-calibration); 0 = typed in on the page
#define AUTO_ANCHORS        1
// ---- 1 = ask A0 to measure the anchors again after every rover start (the page shows "Auto-calibration in Process")
#define CALIBRATE_ON_START  1
// ---- if A0 is not heard within this many seconds, the last saved layout is used
#define CALIB_WAIT_A0_S     30

// ---- session log kept in the WROVER's PSRAM (download it from the page: Display -> Download the session log)
#define LOG_BUFFER_KB       1024
