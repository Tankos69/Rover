#!/usr/bin/env pybricks-micropython
"""EV3 MicroPython 2.0 shovel. Read README.md before enabling power."""

# All angles are signed MOTOR degrees from the same supported starting pose.
# Replace these examples with measurements, then change MEASURE_ONLY to False.
MEASURE_ONLY = True
# (lift B, lift C, tilt A correction). One row per equally spaced lift height.
PATH = [(0, 0, 0), (6, -6, 0)]
CURL = 20      # A reading at the chosen curl limit, relative to level
DUMP = -20     # A reading at the chosen dump limit, relative to level
LIFT_RATE = 12  # maximum motor degrees per second along the lift path
TILT_RATE = 40
MAX_ERROR = (8, 4, 4)  # A, B, C tracking tolerances in degrees
PERIOD = 20  # ms


def clamp(x, low, high):
    return min(high, max(low, x))


def check_config():
    if len(PATH) < 2 or PATH[0] != (0, 0, 0) or CURL * DUMP >= 0:
        raise ValueError("Check zero and tilt limits")
    if min(LIFT_RATE, TILT_RATE) <= 0:
        raise ValueError("Use positive speeds")
    for first, last in zip(PATH, PATH[1:]):
        if len(last) != 3:
            raise ValueError("Use B,C,A rows")
        for i in (0, 1):
            if (last[i] - first[i]) * PATH[-1][i] <= 0:
                raise ValueError("Lift readings must be monotonic")


def segment(position):
    i = min(int(position), len(PATH) - 2)
    return PATH[i], PATH[i + 1], position - i


def targets(position, tilt):
    first, last, fraction = segment(position)
    b, c, correction = [x + (y - x) * fraction for x, y in zip(first, last)]
    return (round(tilt + correction), round(b), round(c))


class Shovel:
    def __init__(self):
        check_config()
        self.position = 0.0
        self.tilt = 0.0
        self.blocked = 0
        self.command = (0, 0, 0)

    def update(self, actual, lift, curl, elapsed):
        if elapsed > 200:
            raise RuntimeError("Slow loop")
        # Freeze the entire path if a motor falls behind. Even the faster
        # lift motor cannot keep advancing while its partner is obstructed.
        errors = [abs(x - y) for x, y in zip(self.command, actual)]
        if any(e > 2 * lim for e, lim in zip(errors, MAX_ERROR)):
            raise RuntimeError("Position error")
        if any(e >= lim for e, lim in zip(errors, MAX_ERROR)):
            self.blocked += elapsed
            if self.blocked >= 300:
                raise RuntimeError("Motor lag")
            return self.command
        self.blocked = 0
        seconds = min(elapsed, 40) / 1000.0
        # Use the longest segment so every motor stays within the path rate.
        span = max(abs(y - x) for a, b in zip(PATH, PATH[1:])
                   for x, y in zip(a, b))
        self.position = clamp(self.position + lift * seconds * LIFT_RATE / span,
                              0, len(PATH) - 1)
        direction = 1 if CURL > 0 else -1
        self.tilt = clamp(self.tilt + curl * direction * seconds * TILT_RATE,
                          min(CURL, DUMP), max(CURL, DUMP))
        self.command = targets(self.position, self.tilt)
        return self.command


def brake_all(motors):
    for motor in motors:
        try:
            motor.brake()
        except OSError:
            pass  # Still attempt the other two if a cable was pulled.


def main():
    from pybricks.hubs import EV3Brick
    from pybricks.ev3devices import Motor
    from pybricks.parameters import Port, Button
    from pybricks.tools import StopWatch, wait

    brick = EV3Brick()
    screen = brick.screen
    motors = [Motor(p) for p in (Port.A, Port.B, Port.C)]
    shovel = None if MEASURE_ONLY else Shovel()
    screen.clear()
    screen.print("MEASURE" if MEASURE_ONLY else "POWERED")
    screen.print("Support at zero")
    screen.print("Center to zero")
    while brick.buttons.pressed():
        wait(PERIOD)
    while Button.CENTER not in brick.buttons.pressed():
        wait(PERIOD)
    while brick.buttons.pressed():
        wait(PERIOD)
    for motor in motors:
        motor.reset_angle(0)

    clock = StopWatch()
    last = clock.time()
    display_at = -1
    try:
        while True:
            keys = brick.buttons.pressed()
            if Button.CENTER in keys:
                break
            now = clock.time()
            actual = tuple(m.angle() for m in motors)
            if shovel is not None:
                lift = int(Button.UP in keys) - int(Button.DOWN in keys)
                curl = int(Button.LEFT in keys) - int(Button.RIGHT in keys)
                desired = shovel.update(actual, lift, curl, now - last)
                for motor, angle in zip(motors, desired):
                    motor.track_target(angle)
            last = now
            if now >= display_at:
                screen.clear()
                screen.print("MEASURE" if MEASURE_ONLY else "CONTROL")
                screen.print("B lift", actual[1])
                screen.print("C lift", actual[2])
                screen.print("A tilt", actual[0])
                screen.print("Center stops")
                display_at = now + 250
            wait(PERIOD)
    except (RuntimeError, OSError) as exc:
        brake_all(motors)
        screen.clear()
        screen.print("STOPPED")
        screen.print(str(exc))
        brick.speaker.beep()
        wait(4000)
    finally:
        if not MEASURE_ONLY:
            brake_all(motors)


if __name__ == "__main__":
    main()
