# Automotive Engine Control Module Simulator - for generic EOBD-II CAN, for course ATT 1424

A scan-tool target for the bench: up to four ECUs per vehicle on ISO 15765-4
CAN (500 kbps, 11-bit), driven from captured Autel MS906 Pro data, with fault
injection, real DTC tiers, readiness monitors, freeze frames, a glitch demo
and an instructor web page on the box's own Wi-Fi.

## Vehicles

| Slot | Vehicle | Responders | VIN in firmware |
|---|---|---|---|
| 1 | 2012 Nissan Versa 1.6, CVT | 7E8 ECM, 7E9 TCM | 3N1CN7AP3CL500456 |
| 2 | 2016 Impala Limited 3.6 V6 | 7E8 ECM, 7EA TCM, 7EB fuel pump module | 2G1WA5E36G1500789 |
| 3 | 2018 Sierra 2500HD L5P diesel | 7E8 ECM, 7EA TCM, 7EE (unidentified) | 1GT12TEY9JF500123 |
| 4 | 2017 Ford F-150 Raptor 3.5 HO EcoBoost (no capture, inferred) | 7E8 PCM, 7E9 TCM | 1FTFW1RG2HF500679 |

VINs keep the real WMI, VDS, year and plant so the tool decodes the right
truck; the serial is replaced and the check digit recalculated. The real
VINs are not in this folder. The Raptor (slot 4) has no capture: every
value is inferred, and it arrives with underboost P0299 plus lean both
banks P0171/P0174, trims driven up, and an idle stall - about 2 s after
start at 0 APP / 0 VSS the red/green run LEDs flicker back and forth
with rpm sagging, then it dies to solid red. Throttle above 10% keeps
it running. The pedal drifts back to 10% when released, not zero, so
10% is the resting state that keeps it alive; a student turns APP
all the way to zero to make it stall, and only at 0 APP and 0 VSS -
rolling with VSS drawing rpm up keeps it alive at zero throttle.
The two faults are separate toggles: P0299 caps actual boost near
baro while the command climbs, and the lean fault is a vacuum leak,
so trims are dramatic at low pedal (LTFT about +22% at 10% APP) and
trend toward normal as APP rises and the leak becomes a small share
of total airflow. The stall belongs to the lean fault only.
Switching a fault off on the instructor page is its repair.

The Versa carries a P0340 camshaft position sensor fault toggle:
while it is on, the comprehensive component monitor shows incomplete
and crank stretches from 0.9 s to 5 s. Clearing codes on the
Versa and the F-150 set P1000 (confirmed, no MIL) and put every
supported ECM
monitor incomplete. P1000 clears, and the monitors complete, only
after a completed drive cycle with no fault toggles active; any
toggle change or another code clear restarts that drive cycle.
Monitors stage in a realistic order rather than completing at once,
and a code stored at least as pending blocks its own monitor:
P0299 holds CCM and catalyst incomplete, P0171/P0174 hold fuel
system and catalyst. EVAP additionally needs fuel between 15% and
85% and no EVAP code pending or confirmed. P1000 does not clear on
elapsed drive time alone; it stays until every supported monitor
has actually completed, so driving below 15% fuel holds both the
EVAP monitor and P1000. Permanent codes erase per code, only once
the monitor that owns the code has completed: P0299 waits for CCM
and catalyst, lean codes for fuel system and catalyst, EVAP codes
for EVAP. Drive time alone never erases a permanent code.

The Sierra serves exhaust pressure on PID 73 (not in the original
capture; GM shows the sensor in the L5P ECM pinout) and carries a
P0471 fault toggle that skews EBP +15 kPa. At key-on, MAP, BARO,
boost, and EBP should all read atmosphere, so the skew fails the
KOEO correlation check before cranking, the same test from the old
International 7.3L performance diag sheet. The Sierra also carries
a fabricated Mode 06 table (GM IDs: PM filter monitor $B2, boost
$85, NOx catalyst $98) and a Mode 08 TID $02 service regeneration.
The truck loads with soot at 72.2%: DPF delta pressure reads high
and $B2/F8 sits near its limit. The regen refuses with
conditionsNotCorrect unless the engine is running at operating
temperature, stopped, pedal released, and P0471 is neither pending
nor current. Accepted, it holds 1500 rpm for 60 s (LCD shows
REGEN with countdown and soot), exhaust temps climb, soot falls to
about 12%, and delta pressure and the $B2 values drop to healthy,
still above zero. Polling Mode 08 again reports in-progress, then
complete. Touching the pedal, rolling, or shutting down aborts it.

Every profile value is marked **MEASURED** (read off the car) or
**INFERRED** (chosen, or derived by a stated rule). CALID and CVN are
**PLACEHOLDER** on all three until Mode 09 is captured.

## Layout

```
lib/obdsim/src/   portable C++17, no Arduino: profiles, model, DTCs, ISO-TP, services
src/              firmware: TWAI, LCD, encoders, run button + LEDs, DLC pin 16, CEL, Wi-Fi + web page
test/host/        g++ test that plays scan tool against lib/obdsim
tools/vin_check.py  VIN obfuscation + check digit
```

## Build

1. `cp include/secrets.example.h include/secrets.h`, then set the password and
   station number. Flashed with the placeholder, the LCD warns at boot.
2. `pio run -t upload` (default env is `s3_n16r8`, the DevKitC-1 N16R8;
   use `-e s3_supermini` for the SuperMini).
3. Host tests, no hardware needed: `cd test/host && make`. Currently 889 checks,
   0 failed. They check captured raw bytes come back byte-for-byte (Impala rail
   0x018E, EVAP 0xFE2A, Versa PID 01 = 81 07 E5 A5 ...), ISO-TP block size and
   N_Bs timeout, the tier lifecycle, Mode 04, permanent codes, and the glitch demo.

Firmware update over Wi-Fi (OTA): after the first USB flash of a build that
includes OTA, later builds can go on without a cable. Build without uploading
(`pio run`), join the box's Wi-Fi network, open `http://192.168.4.1/update`,
choose `.pio/build/s3_n16r8/firmware.bin` (the file for this board and env,
not the `.elf`, bootloader or partitions file), and press Update. The box
turns the key off, writes the new firmware, and restarts to key off. Do not
turn it off while it is updating. A failed update leaves the old firmware
running; flash by USB to recover. The update page is deliberately not linked
from the instructor page, and anyone who can join the access point can flash
the box, so keep the AP password to the instructor. Any change to the
partition scheme still needs a USB flash.

Phones staying connected: the box has no internet, and Android in
particular will ditch a no-internet network and switch back to mobile
data or a known Wi-Fi network. The firmware answers the known internet
probe paths (`/generate_204`, `/hotspot-detect.html`, `/connecttest.txt`
and the like) with the exact success reply each system expects, so the
phone stays on the box. The trade-off is the phone thinks it has
internet through the box, so other apps will stall while it is
connected. If a phone still leaves, tap Stay connected when it warns
about no internet, and turn off Switch to mobile data automatically /
Adaptive connectivity / Intelligent Wi-Fi switch-to-better-network
options on that phone.

Onboard RGB LED: the DevKitC-1's addressable LED beside the red power
LED is the access-point client indicator. Amber blink means the AP is
up and nobody has joined; solid green means at least one client (the
instructor phone or laptop) is connected. Board revisions disagree on
the LED data pin (GPIO 38 on v1.1, GPIO 48 on the initial version and
most clones), so the firmware drives both, neither being used for
anything else. On the YD-ESP32-S3 clone, bridge the solder-jumper pads
marked RGB beside the LED or it is not connected at all; that ties
GPIO 48 to the LED data input. Leave the IN-OUT pads open: they make
the 5V header pin a USB 5V output, and in this build the buck
converter feeds 5V in. The small green LED beside the red power LED is a
different animal: it is the CH343 bridge's TX activity light, flashing
with the diagnostic serial log whenever CAN traffic is being logged.
It is not controllable and needs no attention.

## Pins (DevKitC-1 N16R8, default)

| Function | GPIO |
|---|---|
| LCD SDA / SCL | 8 / 9 |
| Profile encoder A / B / push | 7 / 6 / 10 |
| ECT encoder A / B | 2 / 1 |
| APP encoder A / B | 12 / 11 |
| VSS encoder A / B | 14 / 13 |
| Run button, momentary (to ground) | 15 |
| Run LED, red / green (individual) | 21 / 47 |
| CAN TX / RX (SN65HVD230) | 4 / 5 |
| DLC pin 16 switch | 17 |
| CEL, yellow LED | 18 |

Off the strapping pins (0, 3, 45, 46), USB (19, 20) and the flash/PSRAM bus
(26-37, plus 35-37 for octal PSRAM on the N16R8). GPIO 16 is spare.
Encoders: middle pin to ground, 5.1k pull-ups to the 3.3 V rail and
0.1 uF debounce caps to ground as built, resistor from the pin to 3.3 V,
cap from the same pin to ground. Ten of each in total: eight for the
encoder A and B lines, plus two for the implemented push switches
(profile push and run push). The firmware turns the internal pull-ups
off and uses the PCNT glitch filter. If one click moves two steps, set
`COUNTS_PER_DETENT` to 2 in `src/main.cpp`. A and B were swapped in
hardware on Dec 10, 2026, so the A/B numbers in the table above are the
swapped GPIO numbers. Turning an encoder clockwise still increases its
value, as before.

Run button: one momentary, to ground, INPUT_PULLUP. It cycles
OFF -> KOEO -> KOER -> OFF, like a push-to-start car and the ATech trainers.
The teacher web page still has separate Key / Start / Stall controls.

Run LED: three individual LEDs, not a bicolor. Each anode goes to 3.3 V,
each cathode via a 330 ohm resistor to its GPIO. They are active-low:
LOW = on, HIGH = off, the GPIO sinks the current. Off = key off, red =
KOEO, green = KOER (red during the ~0.9 s crank, green once running).
Both off while a vehicle change is in progress. Red here is a run-state
colour, not a fault. On the SuperMini, GPIO 21 and 47 are back pads, not
side headers. At 330 ohm each LED draws about 3-4 mA, well under the S3's
sink limit, so direct GPIO drive is fine. If the green looks dim, drop its
resistor to 220 ohm; do not go below 150 ohm.

LCD: 20x4 on a PCF8574 backpack at 0x27 (0x3F if it is a PCF8574A), SDA
GPIO 8, SCL GPIO 9. The S3 is not 5 V tolerant (3.6 V absolute maximum),
and the backpack pulls SDA and SCL up to its own VCC. Power the backpack
from 5 V, like the J1850 box, and run SDA and SCL through a bidirectional
level shifter (2-channel BSS138 board): LV side 3.3 V from the DevKitC,
HV side 5 V, common ground. Do not wire the backpack straight to GPIO 8/9
at 5 V, and do not power it from 3.3 V instead, the contrast goes faint.

CEL: yellow panel LED, not a 12 V lamp. Anode to 3.3 V, cathode via 220 ohm
to GPIO 18 as built, about 5 mA. At 330 ohm it was too dim; do not go below
150 ohm. LOW = on, HIGH = off, direct drive, no transistor. At KOEO it
is on for the bulb check; while running it is on for current codes, not 
pending or permenant.

DLC pin 16 goes through a high-side switch, as built: an IRF4905 P-channel
MOSFET driven by a BC548 NPN transistor. BC548 emitter to ground, collector
through about 1k to the IRF4905 gate, 10k pull-up from gate to 12 V so it
stays off at boot, and GPIO 17 to the BC548 base through about 1k. Do not
wire GPIO 17 straight to the base with no base resistor. HIGH on GPIO 17
means pin 16 powered, matching the firmware. Feed pin 16 after the fuse
and TVS. Confirm the pinout of the exact BC548 package in hand before
wiring; do not assume the leg order from the part number alone. 120 ohm
termination on the box: the simulator is the only node besides the tool.

## How it behaves

- **Startup:** Wi-Fi and the web page come up first, then pin 16 powers the
  tool, with the Versa loaded as captured. The box boots to key off, run
  LED off, network quiet: the tool is powered but no ECU answers until
  the run button is pressed. That is deliberate. Students so often try
  to handshake with a car that is off, so the habit here is connect the
  tool, then turn the car on. First press is KOEO (red LED), second
  press cranks and runs (green LED).
- **Vehicle change:** CAN stops, pin 16 drops for 5 s (adjustable), the new
  profile loads in its captured state, pin 16 comes back. The tool reboots and
  sees a different car, the way it does on a real swap. The new vehicle
  loads key off, same as boot. A change can be started from KOEO or KOER,
  like a tech pulling the DLC cable with the car still on. Pin 16 stays
  powered at all other times, including key off.
- **Key and engine:** one momentary run button cycles OFF -> KOEO -> KOER
  -> OFF. Key off = every module silent (setting), the network goes quiet,
  and the scan tool drops communication but does not assume it was
  disconnected, since pin 16 is still powered. Start cranks ~0.9 s then
  idles. KOEO shows the captured KOEO values (Versa timing raw FF,
  MAF 0.66 g/s) and the CEL bulb-check. To stall the engine, press to key
  off for a moment, then press again to key on; the scan tool usually
  recovers after the ~1 s drop. There is no way to stall and keep the
  computers talking. The pedal springs back 3 s after the
  last change unless held.
- **Stall (teacher web page):** the Stall button stays on the instructor
  page, separate from the run button. It kills the engine while the key
  stays on, so the modules keep talking, RPM drops to 0, and the CEL
  comes on. Use it when the PID display shows values outside the range
  where normal operation is possible, excessively rich or lean for
  instance, so students see the engine die. This is a simulated stall,
  not a key position: in a real car there is no stall-and-keep-talking
  position. It is manual, there is no automatic stall threshold in the
  model yet.
- **CAN diagnostics:** the bottom of the instructor page shows CAN rx
  (OBD frames only, 7DF / 7E0-7E7, after the ID filter), rxAll (every
  frame TWAI received, before that filter), tx, and errors, plus whether
  TWAI is running, its controller state, the last start error and attempt
  count, TWAI error counters, and the last received and last transmitted
  frames with ID, DLC, and data. rxAll climbing while rx stays at zero
  means the tool is polling with IDs the simulator does not answer, for
  example 29-bit functional addressing. TWAI NOT RUNNING with a start
  error means the CAN driver never started; the firmware logs each start
  attempt, received frames, and transmitted frames to Serial and retries
  a failed start every 2 s while no vehicle change is in progress,
  instead of leaving CAN dead until the next reboot. Responses are
  delayed, staggered by module, 10 ms for the first module, 20 ms for
  the second, and so on, inside the 50 ms P2 maximum, like a real ECU
  instead of answering in under a millisecond back-to-back.
- **Live data:** one model drives every PID, so they stay linked: pedal ->
  throttle -> MAP/MAF -> load -> timing; ECT decides open or closed loop;
  front O2 switches about 1 Hz (capped at 2 Hz so a tool polling 2-5 times a
  second doesn't alias it) and STFT moves against it. At warm idle every PID
  equals the capture.
- **Faults and tiers:** continuous faults use the five-second rule: first
  failure = pending + freeze frame, second = confirmed + MIL + permanent.
  Quick trips (setting) lets the second one come 5 s later instead of
  needing a restart. Versa P0444 is checked 5 s after each start, Sierra P1339
  2 s after each key-on, matching how those cars set them. A TCM fault on the
  Impala sets P0700 in the ECM. ECM-offline makes the ECM go silent and the
  TCM log U0100 after 5 s. The Impala FPCM fuel-pressure-sensor fault sets
  P018D in the fuel pump module, pegs PID 0A at the 743 kPa sensor limit in
  both FPCM and ECM, and the FPCM requests the MIL with P069E in the ECM.
- **Mode 06:** Versa, Impala, and Raptor ECMs answer. Beyond the captured O2 monitor
  (MID 01), the Versa carries per-cylinder misfire counts (MID A2-A5, TID
  0B EWMA and 0C current) with cylinder 3 at 84 of a 100-count limit, close
  to P0303 without setting it, and the Impala carries both catalyst monitors
  (MID 21/22, TID 81) at 0.68 and 0.71 against a 0.75 limit, close to
  P0420/P0430 without setting either. Those teaching values are inferred,
  not captured. The Raptor carries a full inferred Mode 06 table (O2,
  catalyst, EVAP, VVT, fuel system, misfire, boost, cam timing)
  with most values near their limits; MID 85 TID 80 reports a
  fail value while P0299 is on and fuel-system MID 81/82 report fail
  values while the lean fault is on. Sierra has no Mode 06 data yet.
- **Mode 04:** clears current, pending, freeze frame, MIL and counters, and
  resets monitors. Permanent codes stay until a full drive cycle passes with
  the fault gone (the Versa TCM's U codes clear on the next key cycle with the
  ECM talking, as captured).
- **Readiness:** the drive cycle runs while running, ECT >= 70 C and speed >
  0, and pauses otherwise. Monitors finish in order across 180 s (setting).
  Versa EVAP won't finish below 15 % fuel, and the car was captured at 3.1 %.
- **Glitch demo:** Random distorts only what the bus reports, for 0.6-1.5 s
  at a time, so it never sets a code. Scripted is a 30 s recording (ECT drop
  at 12 s, RPM drop at 20 s, VSS spike at 26 s) you can pause and step 50 ms at a
  time from the page while the tool shows the frozen value.

## Not done yet

- **Not run on hardware.** It compiles for the S3 (flash 78.8 %, RAM 16.8 %, no
  warnings in this code; the only ones come from the LCD and encoder libraries) and
  the host tests pass; the first bench session is where TWAI timing, the
  encoder direction and the LCD address get proven.
- **Next capture list:** Mode 09 (CALID, CVN, ECU names) on all three; Sierra
  PID 01 bytes, Mode 07/0A and a real P1339 freeze frame; Sierra PIDs 86, 8C,
  94 and 98 (listed on the Autel but their layouts aren't modeled); Impala KOEO
  values; the Impala ECM's PIDs above 68; the ISO-TP padding byte for each car;
  the PID 8B distance scaling.
- The 7EE module on the Sierra is named "NotCaptured" until its Mode 09
  PID 0A is read.
