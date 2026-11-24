"""Little square: an iRobot Create 2 plays a tune, then drives a slow square and plays another.

The square is ``SIDE_M`` on each side, driven at ``SPEED_M_S`` and turned left at ``TURN_RAD_S``
on the spot, by the robot's own wheel odometry. Each side and each turn also has a time limit, so a
slipping wheel can't keep it going. Every tick it reads the bumpers, the cliff sensors and the wheel
drops (``get_sensors()``, which crosses to the robot's own process). The moment one trips, it stops
the wheels, shows OOPS and ends. The robot's Safe mode also stops it at a cliff by itself.

Every call is short, so ``loop()`` never blocks and a Stop lands on any tick. The wheels stop when
the app ends, however it ends.
"""

from __future__ import annotations

import logging
import math
import sys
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
SAFETY_KEYS = ("any_bump", "any_cliff", "any_wheel_drop")


def tripped(readings: Any) -> str | None:
    """Which safety sensor tripped (``bumper``, ``cliff sensor``, ``wheel drop``), or None."""
    if not isinstance(readings, Mapping):
        return None
    for key, words in zip(SAFETY_KEYS, ("bumper", "cliff sensor", "wheel drop")):
        if readings.get(key):
            return words
    return None


def turned(start: float, now: float) -> float:
    """How far the heading turned from ``start`` to ``now``, in radians, the short way round."""
    return (now - start + math.pi) % (2 * math.pi) - math.pi


class LittleSquare(App):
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
        self._phase_tick = 0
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
        self._phase_tick = self.tick
        self._mark = self._odometry()
        self._turned = 0.0
        self._last_theta = self._mark[2]
        if phase == "side":
            self.robot.move_base(SPEED_M_S, 0.0, 0.0)
        elif phase == "turn":
            self.robot.move_base(0.0, 0.0, TURN_RAD_S)

    def _over_time(self, planned_s: float) -> bool:
        return (self.tick - self._phase_tick) / self.rate_hz > planned_s * SLACK + 1.0

    def loop(self) -> None:
        if self.ended:
            return
        why = tripped(self.robot.get_sensors())
        if why is not None and self.phase in ("side", "turn"):
            self.robot.stop_base()
            self.stopped_by = why
            self.robot.display("OOPS")
            self.robot.play_notes(OOPS_TUNE)
            log.warning("The %s tripped, so the robot stopped.", why)
            self._end()
            return
        if self.phase == "start":
            if (self.tick - self._phase_tick) / self.rate_hz >= START_WAIT_S:
                self._enter("side")
            return
        if self.phase == "side":
            x, y, _ = self._odometry()
            gone = math.hypot(x - self._mark[0], y - self._mark[1])
            if gone >= SIDE_M or self._over_time(SIDE_M / SPEED_M_S):
                self.robot.stop_base()
                self.side += 1
                log.info("Side %d of %d.", self.side, SIDES)
                self._enter("turn" if self.side < SIDES else "end")
            return
        if self.phase == "turn":
            theta = self._odometry()[2]
            self._turned += turned(self._last_theta, theta)
            self._last_theta = theta
            if self._turned >= math.pi / 2 or self._over_time((math.pi / 2) / TURN_RAD_S):
                self.robot.stop_base()
                self._enter("side")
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
