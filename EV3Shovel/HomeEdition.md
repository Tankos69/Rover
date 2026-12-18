# Shovel for EV3 Home Edition 1.4.5

Download [Shovel.ev3](Shovel.ev3) with GitHub's Download raw file button.
Use File → Open in the original LEGO MINDSTORMS EV3 software. Select the
program tab you want before downloading it to the brick. No Python required.
The project contains editable EV3-G blocks. Archive integrity, XML references
and sequence wiring were checked, but LEGO application compatibility and
physical operation have not been tested.

## First test

Disable rover drive power. Support the empty arm and bucket with a fixture,
disconnect motor outputs mechanically from the linkages, and keep the
motors plugged into the EV3. Connect the tilt motor to A, the upper large
motor to B and the lower large motor to C. Mark shafts to see small changes.
Run **Check**. Release the launch button and wait two seconds.

| Key | Check | Shovel |
| --- | --- | --- |
| Up | B +5° | B +5°, C −5° |
| Down | C −5° | B −5°, C +5° |
| Left | A +20° | A +20° |
| Right | A −20° | A −20° |
| Center | No action | Up and Left together |
| Back | Exit | Exit |

All angles are motor shaft angles. Commands use 15% power and brake at
the end of each step. Tap one button at a time and allow the step to finish.
For Center, hold briefly so both parallel loops see the press, then release.
Use Back to stop if a motor jams. Releasing a button does not cancel a step.
Braking does not guarantee support against gravity.

## Match the linkage before attaching

Verify that the B and C directions and travel ratio agree with the linkage
at each height. The signs and equal lift travel are guesses. In Shovel, open
the upper Brick Buttons switch tabs for Up, Down and Center to edit the Move
Tank powers. Reverse the appropriate sign consistently in all three tabs.
The lower switch handles A for Left, Right and Center. Edit the medium motor
blocks there if needed. Test Shovel with shafts detached before connecting.
If the linkage needs a varying ratio, do not run this fixed-ratio project
under load. Re-align shafts at the supported starting pose before attaching.

This manual version has no automatic travel limits, stall detection or bucket
leveling. Repeated presses can drive past a mechanical stop. Keep the bucket
empty and the mechanism supported until you verify motion and clearance.
