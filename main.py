"""Little square: an iRobot Create 2 plays a tune, then drives a slow square and plays another.

The square is ``SIDE_M`` on each side, driven at ``SPEED_M_S`` and turned left at ``TURN_RAD_S``
on the spot, by the robot's own wheel odometry. Every tick it reads the bumpers, the cliff sensors,
the wheel drops and the Open Interface mode (``get_sensors()``, which crosses to the robot's own
process). It stops the wheels and ends the run the moment:

- a bumper, a cliff sensor or a wheel drop trips;
- the robot has left Safe mode (Passive: the robot's own safety stop);
- the reading is older than ``FRESH_S``, or there is none: the driver hands back its last good
  reading when a poll fails, and its odometry then stops too, while the robot keeps the last
  speed it was given (it has no timeout of its own);
- a side or a turn takes longer than its time limit, by this computer's clock: a slipping wheel or
  odometry that stopped counting.

Every call is short, so ``loop()`` never blocks and a Stop lands on any tick. The wheels stop when
the app ends, however it ends.
"""

from __future__ import annotations

import logging
import math
import sys
import time
from collections.abc import Mapping
from typing import Any

from monorobot.hal.rpc_protocol import StoppedByUser
from monorobot.sdk.app import App

log = logging.getLogger("little-square")

CREATE2 = frozenset({"irobot_create2"})
SIDE_M = 0.4
SPEED_M_S = 0.1              # a fifth of the robot's top speed
TURN_RAD_S = 0.5             # about 29 degrees a second
SIDES = 4
SLACK = 1.5                  # a side or a turn may take this many times its planned time, plus a second
START_TUNE = [(67, 10), (72, 10), (76, 10), (79, 20)]          # G C E G
END_TUNE = [(79, 10), (76, 10), (72, 10), (67, 10), (72, 24)]  # G E C G C
OOPS_TUNE = [(48, 32)]                                          # one low C
START_WAIT_S = 1.5
FRESH_S = 0.5                # a sensor reading older than this is not trusted
OI_PASSIVE = 1
SAFETY_KEYS = ("any_bump", "any_cliff", "any_wheel_drop")


def tripped(readings: Any) -> str | None:
    """Why the robot must stop now, or None: a safety sensor, Passive mode, or a reading too old or missing."""
    if not isinstance(readings, Mapping):
        return "no sensor reading"
    for key, words in zip(SAFETY_KEYS, ("bumper", "cliff sensor", "wheel drop")):
        if readings.get(key):
            return words
    age = readings.get("age_s")
    if not isinstance(age, (int, float)) or age > FRESH_S:
        return "no fresh sensor reading"
    if readings.get("oi_mode") == OI_PASSIVE:
        return "robot's own safety stop (Passive mode)"
    return None


def turned(start: float, now: float) -> float:
    """How far the heading turned from ``start`` to ``now``, in radians, the short way round."""
    return (now - start + math.pi) % (2 * math.pi) - math.pi


class LittleSquare(App):
    def now(self) -> float:
        """This computer's clock, in seconds: the time limits never count on the loop's ticks."""
        return time.monotonic()

    def setup(self) -> None:
        if self.config.robot.type not in CREATE2:
            raise RuntimeError("Little square runs on the iRobot Create 2.")
        self.phase = "start"
        self.side = 0
        self.ended = False
        self.stopped_by: str | None = None
        self._mark: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._turned = 0.0
        self._last_theta = 0.0
        self._since = self.now()
        self.robot.stop_base()
        self.robot.reset_odometry()
        self.robot.display("GO")
        self.robot.play_notes(START_TUNE)
        log.info("Driving a %d cm square. Clear about 70 cm of floor ahead and to the left.", round(SIDE_M * 100))

    def _odometry(self) -> tuple[float, float, float]:
        x, y, theta = self.robot.get_odometry()
        return float(x), float(y), float(theta)

    def _enter(self, phase: str) -> None:
        self.phase = phase
        self._since = self.now()
        self._mark = self._odometry()
        self._turned = 0.0
        self._last_theta = self._mark[2]
        if phase == "side":
            self.robot.move_base(SPEED_M_S, 0.0, 0.0)
        elif phase == "turn":
            self.robot.move_base(0.0, 0.0, TURN_RAD_S)

    def _over_time(self, planned_s: float) -> bool:
        return self.now() - self._since > planned_s * SLACK + 1.0

    def _halt(self, why: str) -> None:
        """Stop the wheels, say why, and end."""
        self.robot.stop_base()
        self.stopped_by = why
        self.robot.display("OOPS")
        self.robot.play_notes(OOPS_TUNE)
        log.warning("Stopped: the %s.", why)
        self._end()

    def loop(self) -> None:
        if self.ended:
            return
        why = tripped(self.robot.get_sensors())
        if why is not None and self.phase in ("side", "turn"):
            self._halt(why)
            return
        if self.phase == "start":
            if self.now() - self._since >= START_WAIT_S:
                if why is not None:
                    self._halt(why)          # nothing drives on a reading it can't trust
                    return
                self._enter("side")
            return
        if self.phase == "side":
            x, y, _ = self._odometry()
            gone = math.hypot(x - self._mark[0], y - self._mark[1])
            if gone >= SIDE_M:
                self.robot.stop_base()
                self.side += 1
                log.info("Side %d of %d.", self.side, SIDES)
                self._enter("turn" if self.side < SIDES else "end")
            elif self._over_time(SIDE_M / SPEED_M_S):
                self._halt(f"side took too long ({gone * 100:.0f} of {SIDE_M * 100:.0f} cm): a wheel may slip")
            return
        if self.phase == "turn":
            theta = self._odometry()[2]
            self._turned += turned(self._last_theta, theta)
            self._last_theta = theta
            if self._turned >= math.pi / 2:
                self.robot.stop_base()
                self._enter("side")
            elif self._over_time((math.pi / 2) / TURN_RAD_S):
                self._halt("turn took too long: a wheel may slip")
            return
        if self.phase == "end":
            self.robot.display("DONE")
            self.robot.play_notes(END_TUNE)
            log.info("Done.")
            self._end()

    def _end(self) -> None:
        self.ended = True
        self.phase = "done"
        self.finish()

    def on_shutdown(self) -> None:
        if getattr(self, "phase", None) is None:
            return
        try:
            self.robot.stop_base()
        except StoppedByUser:
            pass


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    sys.exit(LittleSquare.from_config("robot.yaml").run())
