"""Little square: the path on a simulated base, the speeds, the safety stops, a Stop, and the built package."""

from __future__ import annotations

import logging
import math

import pytest
from conftest import built_manifest, make_app, run_ticks

VERSION = "0.1.0"
RATE_HZ = 20


class FakeCreate:
    """A Create 2 double: integrates the last ``move_base`` once a tick (each ``get_sensors()`` is one tick) into
    odometry, and trips a sensor at a chosen tick. ``slip`` scales how far the wheels really get."""

    def __init__(self, *, trip_at: int | None = None, trip: str = "any_bump", slip: float = 1.0) -> None:
        self.x = self.y = self.theta = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.calls: list[tuple[str, tuple]] = []
        self.path: list[tuple[float, float]] = []
        self.ticks = 0
        self.trip_at, self.trip, self.slip = trip_at, trip, slip
        self.devices: dict = {}

    def _note(self, name: str, *args) -> None:
        self.calls.append((name, args))

    def names(self) -> list[str]:
        return [n for n, _ in self.calls]

    def get_sensors(self) -> dict:
        dt = 1.0 / RATE_HZ
        vx, _, vyaw = self.cmd
        self.theta += vyaw * dt * self.slip
        self.x += vx * dt * self.slip * math.cos(self.theta)
        self.y += vx * dt * self.slip * math.sin(self.theta)
        self.path.append((self.x, self.y))
        self.ticks += 1
        readings = {"any_bump": False, "any_cliff": False, "any_wheel_drop": False, "oi_mode": 2, "age_s": 0.01}
        if self.trip_at is not None and self.ticks >= self.trip_at:
            readings[self.trip] = True
        return readings

    def get_odometry(self) -> list[float]:
        return [self.x, self.y, self.theta]

    def reset_odometry(self) -> None:
        self._note("reset_odometry")
        self.x = self.y = self.theta = 0.0

    def move_base(self, vx: float, vy: float, vyaw: float) -> None:
        self._note("move_base", vx, vy, vyaw)
        self.cmd = (vx, vy, vyaw)

    def stop_base(self) -> None:
        self._note("stop_base")
        self.cmd = (0.0, 0.0, 0.0)

    def display(self, text: str) -> None:
        self._note("display", text)

    def play_notes(self, notes, song_slot: int = 1) -> None:
        assert len(notes) <= 16 and all(31 <= n <= 127 and 0 < d <= 255 for n, d in notes)
        self._note("play_notes", notes)


def run(main, base: FakeCreate, ticks: int = 4000):
    app = make_app(main, base, "irobot_create2")
    run_ticks(app, ticks)
    return app


def test_drives_a_square_and_comes_back_near_its_start(main, caplog):
    caplog.set_level(logging.INFO, logger="little-square")
    base = FakeCreate()
    app = run(main, base)
    assert len(app.finish_calls) == 1 and app.phase == "done" and app.stopped_by is None
    assert math.hypot(base.x, base.y) < 0.05
    assert abs(math.degrees(base.theta) - 270.0) < 10.0     # three left turns
    xs, ys = zip(*base.path)
    assert -0.05 <= min(xs) and max(xs) <= main.SIDE_M + 0.05 and -0.05 <= min(ys) and max(ys) <= main.SIDE_M + 0.05
    assert base.names()[-2:] == ["display", "play_notes"] and base.calls[-2][1] == ("DONE",)
    assert base.cmd == (0.0, 0.0, 0.0)
    lines = [r.getMessage() for r in caplog.records if r.name == "little-square"]
    assert lines[1:] == ["Side 1 of 4.", "Side 2 of 4.", "Side 3 of 4.", "Side 4 of 4.", "Done."]


def test_never_faster_than_a_fifth_of_top_speed(main):
    base = FakeCreate()
    run(main, base)
    moves = [args for name, args in base.calls if name == "move_base"]
    assert moves and all(0.0 <= vx <= 0.1 and vy == 0.0 and 0.0 <= vyaw <= 0.5 for vx, vy, vyaw in moves)
    assert not any(vx and vyaw for vx, _, vyaw in moves), "it drives or turns, never both"


def test_a_bump_stops_the_wheels_at_once_and_ends(main, caplog):
    caplog.set_level(logging.INFO, logger="little-square")
    base = FakeCreate(trip_at=60)
    app = run(main, base)
    assert app.stopped_by == "bumper" and len(app.finish_calls) == 1
    assert base.names()[-3:] == ["stop_base", "display", "play_notes"]
    assert ("display", ("OOPS",)) in base.calls
    assert base.ticks == 60, "nothing after the tick that tripped"
    assert "The bumper tripped, so the robot stopped." in [r.getMessage() for r in caplog.records]


@pytest.mark.parametrize("trip,words", [("any_cliff", "cliff sensor"), ("any_wheel_drop", "wheel drop")])
def test_a_cliff_or_wheel_drop_stops_it_too(main, trip, words):
    base = FakeCreate(trip_at=100, trip=trip)
    app = run(main, base)
    assert app.stopped_by == words
    assert base.cmd == (0.0, 0.0, 0.0)


def test_a_slipping_wheel_cannot_keep_it_going(main):
    base = FakeCreate(slip=0.1)                 # odometry never reaches the side's length
    app = run(main, base, 20000)
    assert len(app.finish_calls) == 1
    side_s = main.SIDE_M / main.SPEED_M_S * main.SLACK + 1.0
    turn_s = (math.pi / 2) / main.TURN_RAD_S * main.SLACK + 1.0
    assert app.tick / RATE_HZ <= main.START_WAIT_S + 4 * side_s + 3 * turn_s + 1.0


def test_stopped_part_way_the_wheels_stop(main):
    base = FakeCreate()
    app = make_app(main, base, "irobot_create2")
    run_ticks(app, 80)
    assert base.cmd != (0.0, 0.0, 0.0)
    app.on_shutdown()
    assert base.cmd == (0.0, 0.0, 0.0)


def test_runs_only_on_a_create2(main):
    app = make_app(main, FakeCreate(), "unitree_go2")
    with pytest.raises(RuntimeError, match="Create 2"):
        app.setup()
    app.on_shutdown()


def test_the_turn_counts_the_short_way_round(main):
    assert main.turned(math.radians(170), math.radians(-170)) == pytest.approx(math.radians(20))
    assert main.turned(0.0, math.radians(-10)) == pytest.approx(math.radians(-10))


def test_built_manifest(tmp_path):
    manifest, names = built_manifest(tmp_path)
    assert manifest["name"] == "little-square"
    assert manifest["version"] == VERSION
    assert manifest["author"] == {"handle": "grand-wizard-create"}
    assert manifest["compat"]["robots"] == ["irobot_create2"]
    assert manifest["devices"] == {"required": [], "optional": []}
    assert sorted(names) == [".gitignore", "LICENSE", "NOTICE", "README.md", "main.py", "manifest.json",
                             "pyproject.toml", "robot.yaml"]
