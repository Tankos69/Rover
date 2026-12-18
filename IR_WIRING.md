# Two onboard Unos and a separate IR beacon

Use classic 5 V, 16 MHz Uno boards and Arduino AVR Boards 1.8.6 or newer.
Upload each sketch with motor power off. Only the main Uno drives the rover.
The original standalone IRFollower sketch is retired. Disconnect any motor
signals from the second Uno before applying power.

| Board | Upload | Connections |
| --- | --- | --- |
| Main rover Uno | [RoverController](RoverController/RoverController.ino) | USB commands, throttle, steering, display, MPU-6500 and I²C |
| Second rover Uno | [IRSensor](IRSensor/IRSensor.ino) | Two TSOP31238 receivers and I²C only |
| Separate handheld unit | [IRBeacon](IRBeacon/IRBeacon.ino) | SFH4546 driver and its own supply |

## Connect the two onboard boards

Power down first. Use short wires. Keep the existing MPU-6500 connected
in parallel as described in [sensor wiring](SENSOR_CONTROL.md).

| Main Uno | Second Uno | Purpose |
| --- | --- | --- |
| A4 / SDA | A4 / SDA | I²C data |
| A5 / SCL | A5 / SCL | I²C clock |
| GND | GND | Common reference |

Power both boards from appropriate regulated supplies, for example their
own USB ports. Do not join 5 V outputs from separate supplies. Power both
together during use. Never apply 9 V to 5 V or signal pins. Keep wires
clear of wheels and steering linkages.

Use one pair of pull-ups on the Uno side if absent (typically 4.7 kΩ from
each line to 5 V). Use a bidirectional I²C level shifter between that bus and
a 3.3 V MPU unless the breakout explicitly supports 5 V I²C. The two Unos
share the 5 V side. The main Uno polls address 0x32 at 100 kHz during follow.
The MPU uses 0x68 or 0x69. D0/D1 remain available for USB serial.
Custom motor assignments on A4 or A5 disable the IR link.

## Main Uno

| From | To |
| --- | --- |
| D9 | Throttle logic input |
| D10 | Steering logic input |
| GND | Motor controller signal ground |
| D2–D7, D12, A0–A3 | [Existing display wiring](DISPLAY_WIRING.md) |

Disconnect competing radio receiver outputs. Check 5 V logic compatibility.
Retain the motor driver and motor power system. Never drive motors from GPIO.

## Second Uno

Use the bare receiver signal names below. **Confirm the numbered pins against
the manufacturer's package drawing before powering up.** Breakout boards may
reorder the pins. Left and right are as seen looking forward from the rover.

| From | To |
| --- | --- |
| Left TSOP31238 OUT (1) | D8 |
| Right TSOP31238 OUT (1) | D11 |
| Each TSOP31238 GND (2) | Second Uno GND |
| Each TSOP31238 VS (3) | Second Uno 5 V via its own 100 Ω resistor |
| Each receiver VS after resistor | 100 nF ceramic capacitor to its GND, close to the leads |

Mount the receivers at the front facing slightly outward. Add an opaque
vertical divider or short IR-blocking tubes. Adjust until the left receiver
alone sees a beacon to the left, both see it straight ahead and the right
alone sees it to the right. Reflections can make both detect a side signal.
The receivers report presence only. They cannot measure distance or stop
the rover when it reaches the beacon.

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
There is no electrical connection between the handheld unit and the rover.

## Test and operate from the main Uno

1. Keep motor power off. Open the **main** Uno Serial Monitor at 115200 baud
   with Newline. Wait at least five seconds and allow stationary calibration
   to finish. Use `status` to check the IMU. Following uses IR alone.
2. Send `irtest` for one sample. This cancels movement and requests neutral.
   Expect `IR LOST` with the beacon off. `IR link error` means check power,
   ground, SDA/SCL, board firmware and bus voltage.
3. Switch the beacon on. Repeat `irtest` as you move it across the front.
   Expect `IR LEFT`, `IR BOTH`, `IR RIGHT`. If reversed, power down and swap
   the two receiver outputs on the second board. Adjust shielding if both
   receivers always see the beacon.
4. Secure the rover with wheels raised and an accessible motor cutoff.
   Check neutral before enabling motor power. Send `follow 2` with a visible
   beacon. Expect 15% forward command and 40% steering toward a single
   receiver, centered for both. Verify `stop`, then repeat and block the beacon.
   Confirm the wheels stop and remain stopped after the signal returns.
5. For supervised floor tests use clear space and allow for coasting.
   `follow` runs for up to five seconds. `follow 10` requests ten seconds
   (whole seconds 1–30). Each command replaces any previous route or motion.
   `status` reports the latest bearing during follow. `stop` cancels it.
   Manual driving overrides follow. A serial disconnect alone does not stop
   the rover. There is no obstacle detection or distance measurement.

## Link and failure behaviour

The beacon sends three 500 µs bursts at about 38.1 kHz starting at 0, 2 and
5 ms every 20 ms. Each receiver needs two matching frames. Lock expires
after 60 ms without a valid frame. This pattern is not authenticated.

The sensor returns a byte and its bitwise complement. Bits 0 and 1 indicate
left and right. Bits 2–7 count 10 ms ticks modulo 64. The main Uno checks
for a changing counter before moving and polls every 20 ms. Missing or
corrupt replies, no bearing, 80 ms without counter progress, or expiry of
the requested duration disarm follow. A new command is required to restart.
Allow for loop latency, the next PWM frame (up to 16 ms) and coasting.
A stalled main processor cannot enforce a software stop. Keep the physical
cutoff accessible.

Run `python3 tests/ir_test.py` and `python3 tests/output_test.py` with g++
for simulated optical timing, I²C and motor control. Verify wiring, optical
range, interference, steering and stopping on the actual rover.
