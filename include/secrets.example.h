// Copy this file to include/secrets.h and change both values before flashing.
// secrets.h is git-ignored, so the real password never reaches GitHub.
// There is deliberately no reset procedure on the box: changing the password
// takes a reflash, so a student can't lock the instructor out.
#pragma once

#define SIM_AP_SSID_PREFIX "OBD-SIM"          // the station number is appended: OBD-SIM-1
#define SIM_AP_PASSWORD "CHANGE-ME-PLEASE"   // WPA2, 8-63 characters (also the web login)
#define SIM_STATION 1                        // 1-9, one per box

// The firmware compares against this exact string and shows a warning on the
// LCD at boot if you flashed without changing it.
#define SIM_PLACEHOLDER_PASSWORD "CHANGE-ME-PLEASE"
