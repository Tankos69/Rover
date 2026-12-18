# Rover shovel · EV3 MicroPython 2.0

This standalone EV3 brick program uses Pybricks for LEGO MINDSTORMS EV3.
It does not drive the wheels or need an Arduino connection. The two large
motors follow a shared lift path. The smaller motor adds curl or dump at
any height. No bucket angle sensor is required.

| EV3 output | Connect with a LEGO motor cable |
| --- | --- |
| A | Small motor on the shovel tilt actuator |
| B | Large lift motor on the upper linkage |
| C | Large lift motor on the lower linkage |
| D | Spare |

Use compatible encoder motors. If the upper motor is an NXT motor, check
that the EV3 recognizes it and reports angle changes before commissioning.

## Install

Boot the EV3 with the LEGO Education EV3 MicroPython 2.0 microSD image.
In the MINDSTORMS EV3 MicroPython extension for VS Code, create a project,
replace its main.py with [this file](main.py), connect via USB, select the
brick and press F5 to download and run. The stock EV3 block-programming
environment cannot run this Python file directly.

## Measure before driving

1. Disable rover drive power, empty the bucket and support the arms on a
   stable fixture. Keep hands away from pinches. Maintain cable slack.
   Mark a reproducible low starting pose with the bucket approximately
   level, clear of the floor and away from mechanical stops.
2. Keep `MEASURE_ONLY = True`. Press and release Center at the marked pose.
   All three encoders are zeroed. No drive commands are sent. The arm may
   fall without support. The screen shows signed motor degrees.
3. With the linkage supported, gently move through a small safe lift and
   record B and C together. Never force a gearbox or screw actuator. If
   necessary, decouple the linkages and measure shaft positions against
   matching marked linkage positions before reconnecting at zero. If the
   two lift joints move independently, choose a collision-free sequence of
   paired positions. The program requires each lift shaft to move in one
   direction throughout the lift.
4. Replace PATH in main.py. Each row is (B, C, A correction) in signed
   motor degrees. Keep the first row (0, 0, 0). Start with one short
   measured segment. Add rows for intermediate heights if the ratio changes.
   Negative readings are valid. The angles in the file are examples only.
5. For independent tilt use zero for the third value throughout. To compensate
   for bucket pitch, record A with the bucket level at each height and use
   those readings as the third values. The controller interpolates between
   rows. This is open-loop compensation for bucket pitch.
6. Measure safe curl and dump offsets from each row's A position. Set CURL
   and DUMP to opposite signed offsets safe across **all** heights and
   intermediate positions, leaving clearance before hard stops. Use small
   values for initial tests. These offsets are added to the A correction.
7. Only after verifying travel and signs, set `MEASURE_ONLY = False` and
   download again. Start from exactly the marked pose every run. Press and
   release Center to zero and enable control. Test short taps unloaded,
   first lift, then tilt, then both. Stop immediately if the arms bind.
   Never zero at a different height to bypass a limit.

## Brick controls

| Hold | Action |
| --- | --- |
| Up / Down | Raise / lower both lift motors along the measured path |
| Left / Right | Curl in / dump forward |
| Up + Left | Raise and curl together |
| Down + Right | Lower and tip together |
| Release arrows | Maintain last target while powered |
| Center during operation | End program and brake all motors |

A motor lag pauses all targets. Sustained lag, a large tracking error or
a slow loop ends powered control. Small stalls below the error thresholds
may go undetected. Encoders cannot detect slipping linkages. Lower and
support the shovel before stopping. Braking, a fault, exiting the program
or loss of power can let the arm drop. Avoid prolonged loaded holding.

Run `python3 -B tests/ev3_shovel_test.py` from the repository root for
simulated control tests. Actual motor directions, geometry, payload, and
brick compatibility must be verified on the hardware.
