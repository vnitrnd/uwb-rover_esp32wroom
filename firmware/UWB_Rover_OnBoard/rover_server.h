// rover_server.h - the web server ON THE ROVER (Wi-Fi + mDNS name + web page + WebSocket + anchor A0 + log).
#pragma once
#include <stdint.h>

// called by the main sketch
void rover_server_begin(int resetReason);                                   // in setup(): Wi-Fi, uwb-rover.local, page
void rover_server_report(uint8_t seq, uint8_t mask, const int16_t cm[4]);  // after every UWB ranging cycle

// provided by the main sketch (they read the gyro and drive the motor loop)
bool rover_gyro(float *yawDeg, float *rateDps);                             // false = no gyro heading right now
void rover_apply_command(int mode, float yawDeg, int speed, int turnRate);  // 0 stop, 1 turn to yaw, 2 drive holding yaw
void rover_health(unsigned *recoveries, unsigned *spikes, unsigned *diagCode, unsigned *diagCount);
int rover_turn_power();                                                      // PWM the last turn needed to break loose
uint32_t rover_beacon_age_ms();                                              // ms since A0's beacon was last heard
bool rover_ranging_paused();      // (provided by rover_server.cpp) true while the anchors calibrate: the tag must not poll
