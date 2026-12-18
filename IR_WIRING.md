# Follow an SFH4546 beacon with two TSOP31238 receivers

Use two classic 5 V, 16 MHz Uno boards (ATmega328P). Upload
[IRBeacon](IRBeacon/IRBeacon.ino) to the handheld board and
[IRFollower](IRFollower/IRFollower.ino) to the rover. The follower replaces
RoverController while loaded. It uses the same motor outputs and steering
correction. It does not run routes, the display or the IMU. The optical link
is one-way and sends a repeating beacon pattern. No additional libraries are needed.

## Handheld board

Wire with power disconnected. Identify the SFH4546 polarity and the NPN's
E/B/C leads from the exact packages. Transistor lead order varies.

| From | To |
| --- | --- |
| Uno 5 V | 180 Ω, ¼ W resistor, then SFH4546 anode (+) |
| SFH4546 cathode (−) | Collector of a 2N3904 NPN |
| NPN emitter | Handheld Uno GND |
| Uno D3 | 1 kΩ resistor, then NPN base |
| NPN base | 10 kΩ resistor to emitter to keep the LED off during reset |
| USB power bank or computer | Handheld Uno USB port |

This targets about 19 mA peak with a 1.5 V LED drop and 0.1 V transistor
drop. Keep the series resistor in place. Avoid looking into the infrared LED.
There is no electrical connection between the two Unos.

## Rover board

Use the bare receiver signal names below. **Confirm the numbered pins against
the manufacturer's package drawing before powering up.** Breakout boards may
reorder the pins. Left and right are as seen looking forward from the rover.

| From | To |
| --- | --- |
| Left TSOP31238 OUT (1) | D8 |
| Right TSOP31238 OUT (1) | D11 |
| Each TSOP31238 GND (2) | Rover Uno GND |
| Each TSOP31238 VS (3) | Rover Uno 5 V via its own 100 Ω resistor |
| Each receiver VS after resistor | 100 nF ceramic capacitor to its GND, close to the leads |
| Rover Uno D9 | Throttle logic input on the existing controller |
| Rover Uno D10 | Steering logic input on the existing controller |
| Rover Uno GND | Controller signal ground |
| USB or suitable regulated supply | Rover Uno power, independent of motor outputs |

Disconnect the original radio receiver's signal outputs first. Confirm the
controller accepts 5 V logic. Keep the original motor driver and motor power
wiring. Never drive motors directly from GPIO or supply motor power via USB.

Mount the receivers at the front facing slightly outward. Add an opaque
vertical divider or short IR-blocking tubes. Adjust until the left receiver
alone sees a beacon to the left, both see it straight ahead and the right
alone sees it to the right. Reflections can make both detect a side signal.
The receivers report presence only. They cannot measure distance or stop
the rover when it reaches the beacon.

## Test in order

1. Leave motor power off. Open the rover Serial Monitor at 115200 baud.
   Wait five seconds after reset. With the beacon off, expect `LOST MONITOR`.
2. Turn the beacon on. Move it across the front and check for `LEFT`,
   `BOTH`, then `RIGHT`. Cover each receiver separately. If reversed,
   swap D8 and D11 with power off. Resolve persistent BOTH before driving.
3. Raise the wheels, secure the rover and keep a motor cutoff accessible.
   Confirm neutral outputs, then enable motor power. Send uppercase `F`
   alone when a bearing is visible. Check 15% forward command and 40%
   steering toward the detected side, centered for BOTH. Send `S` to stop.
   Each accepted F starts a fresh five-second window. Line endings are ignored.
4. Block the beacon during a run. After 60 ms without a valid frame on
   either side the follower disarms and requests neutral on the next PWM
   frame (up to another 16 ms). Verify it stays stopped when the beacon
   returns until another F. Neutral allows coasting. Serial disconnect
   alone does not stop the rover.
5. Only then try a short supervised run on a clear floor, with room to coast.
   Keep the beacon ahead and stop before contact. There is no obstacle detection.

## Timing and checks

D3 toggles at about 38.1 kHz during three 500 µs bursts starting at 0, 2
and 5 ms every 20 ms. D8 and D11 read active-low demodulated pulses.
Each channel needs two consecutive matching frames to acquire lock.
This pattern rejects simple interference but is not unique or authenticated.
D9/D10 use Timer1 at 62.66 Hz with 0.5 µs ticks.

Run `python3 tests/ir_test.py` with g++ installed to simulate the two
sketches together. The test assumes ideal demodulation. Verify actual
carrier, receiver response, PWM and steering on the bench.
