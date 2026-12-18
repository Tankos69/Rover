"""Host tests for the EV3 trajectory, using simulated encoder feedback."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'EV3Shovel'))
import main as ev3

assert ev3.MEASURE_ONLY
ev3.PATH = [(0, 0, 0), (12, -6, 3), (18, -18, 5)]
assert ev3.targets(0.5, 1.5) == (3, 6, -3)
arm = ev3.Shovel()
for _ in range(150):
    arm.update(arm.command, 1, 1, 20)
assert arm.command == (25, 18, -18)
assert arm.update(arm.command, 0, 0, 20) == (25, 18, -18)
for _ in range(150):
    arm.update(arm.command, -1, -1, 20)
assert arm.command == (-20, 0, 0)
ev3.CURL, ev3.DUMP = -15, 20
arm = ev3.Shovel()
for _ in range(50):
    arm.update(arm.command, 0, 1, 20)
assert arm.command == (-15, 0, 0)

for index in range(3):
    arm = ev3.Shovel()
    try:
        for _ in range(150):
            actual = list(arm.command)
            actual[index] = 0
            arm.update(actual, 1, 1, 20)
    except RuntimeError as err:
        assert str(err) == 'Motor lag'
        assert abs(arm.command[index]) <= ev3.MAX_ERROR[index]
    else:
        raise AssertionError('stuck motor not detected')

for angles, elapsed in [((0, 10, 0), 20), ((0, 0, 0), 250)]:
    try:
        ev3.Shovel().update(angles, 1, 1, elapsed)
    except RuntimeError:
        pass
    else:
        raise AssertionError('fault not detected')
print('PASS: coordinated lift, tilt, limits, hold, jam and timing faults')

# Exercise the brick loop with simulated buttons, ports and time.
from types import SimpleNamespace as NS

class FakeMotor:
    def __init__(self):
        self.commands = []
        self.braked = False

    def reset_angle(self, angle):
        self.value = angle

    def angle(self):
        return self.value

    def track_target(self, value):
        self.commands.append(value)
        self.value = value

    def brake(self):
        self.braked = True

for measuring in (True, False):
    ev3.MEASURE_ONLY = measuring
    motors = [FakeMotor() for _ in range(3)]
    frames = iter([[], ['center'], []] + [['up', 'left']] * 20 + [[], ['center']])
    brick = NS(buttons=NS(pressed=lambda: next(frames)),
               screen=NS(clear=lambda: None, print=lambda *args: None))
    times = iter(range(0, 1000, 20))
    sys.modules['pybricks.hubs'] = NS(EV3Brick=lambda: brick)
    sys.modules['pybricks.ev3devices'] = NS(Motor=lambda port: motors[port])
    sys.modules['pybricks.parameters'] = NS(Port=NS(A=0, B=1, C=2),
        Button=NS(UP='up', DOWN='down', LEFT='left', RIGHT='right', CENTER='center'))
    sys.modules['pybricks.tools'] = NS(StopWatch=lambda: NS(time=lambda: next(times)),
                                      wait=lambda ms: None)
    ev3.main()
    if measuring:
        assert all(not m.commands for m in motors)
    else:
        assert all(m.braked and m.commands[-1] == m.commands[-2] for m in motors)
        assert motors[0].value < 0 and motors[1].value > 0 and motors[2].value < 0
print('PASS: passive measurement, combined buttons, release and center brake')
