"""The two distance sensors: when a laser reading can be the floor (the same rule as the
UNO firmware), how results combine the sensors, and how follow and the simulated UNO use
the laser."""

from __future__ import annotations

import asyncio
import re
from pathlib import Path

import pytest

from scout.contracts import CarSettings
from scout.robot.detector import Detection
from scout.robot.follow import FollowTuning, laser_distance, plan
from scout.robot.ranging import (
    LASER_FLOOR_CM,
    LASER_FLOOR_TILTS,
    laser_ahead,
    laser_floor_cm,
    laser_reads_floor,
    laser_sees_floor,
    nearest_ahead,
    object_distance,
)
from scout.robot.text import laser_text, reason_phrase
from scout_sim import Physics, World
from scout_sim.uno import SimUno

from .conftest import Harness, plain_world

FIRMWARE_CONFIG = Path(__file__).resolve().parents[3] / "firmware" / "scout_uno" / "src" / "core" / "config.h"


def test_the_floor_table_is_the_firmwares() -> None:
    text = FIRMWARE_CONFIG.read_text()
    table = re.search(r"kLaserFloorCm\[kLaserFloorPoints\]\s*=\s*\{([^}]*)\}", text)
    first = re.search(r"kLaserFloorFirstTilt\s*=\s*(-?\d+)", text)
    step = re.search(r"kLaserFloorTiltStep\s*=\s*(\d+)", text)
    assert table and first and step
    assert tuple(int(v) for v in table.group(1).split(",")) == LASER_FLOOR_CM
    tilts = tuple(int(first.group(1)) + i * int(step.group(1)) for i in range(len(LASER_FLOOR_CM)))
    assert tilts == LASER_FLOOR_TILTS


@pytest.mark.parametrize(
    ("tilt", "floor"),
    [(-40, 18), (-30, 24), (-20, 34), (-10, 56), (0, 150), (-12, 51), (-5, 103), (-35, 21), (-90, 18)],
)
def test_floor_distance_by_tilt(tilt: int, floor: int) -> None:
    # Whole cm, rounded down, as the UNO's integer arithmetic gives them.
    assert laser_floor_cm(tilt) == floor


def test_level_or_up_never_sees_the_floor() -> None:
    assert laser_floor_cm(1) is None and laser_floor_cm(40) is None
    assert laser_floor_cm(None) is None  # unknown tilt: taken as level
    assert not laser_sees_floor(5, 10)


def test_the_motor_boards_floor_rule() -> None:
    # A reading at least 3/4 of the way to the floor can be the floor.
    assert laser_sees_floor(18, -40) and laser_sees_floor(14, -40)  # 14 × 4 = 56 ≥ 18 × 3 = 54
    assert not laser_sees_floor(13, -40)
    assert laser_sees_floor(34, -20) and not laser_sees_floor(25, -20)
    assert laser_sees_floor(300, -20)  # anything further is never too close
    assert laser_sees_floor(120, 0)  # level: a bare floor reads 150 cm


def test_what_the_server_takes_for_the_floor() -> None:
    assert laser_reads_floor(14, -40) and laser_reads_floor(27, -40)  # 3/4 to 3/2 of 18
    assert not laser_reads_floor(13, -40) and not laser_reads_floor(28, -40)
    assert laser_reads_floor(110, -5) and not laser_reads_floor(200, -5)  # past it: a wall
    assert not laser_reads_floor(150, 0) and not laser_reads_floor(150, None)  # level
    assert laser_ahead(34, -20) is None and laser_ahead(25, -20) == 25
    assert laser_ahead(120, 0) == 120 and laser_ahead(200, -5) == 200
    assert laser_ahead(None, 0) is None and laser_ahead(0, 0) is None


def test_nearest_ahead_ignores_the_floor() -> None:
    assert nearest_ahead(80, 40, 0) == 40
    assert nearest_ahead(80, 120, 0) == 80
    assert nearest_ahead(None, 120, 0) == 120
    assert nearest_ahead(80, 34, -20) == 80  # the laser only sees the floor
    assert nearest_ahead(None, None, 0) is None


def test_object_distance_prefers_the_laser_unless_it_looks_past() -> None:
    assert object_distance(42, 40, 0) == (40, "laser")
    assert object_distance(None, 40, 0) == (40, "laser")
    assert object_distance(40, 52, 0) == (52, "laser")  # 1.3 times is still the object
    assert object_distance(40, 53, 0) == (40, "ultrasonic")  # over a low object to the wall
    assert object_distance(40, 30, -30) == (40, "ultrasonic")  # the laser reads the floor
    assert object_distance(None, None, 0) == (None, None)


def test_texts() -> None:
    assert laser_text(153) == "the laser reads 153 cm to the middle of the picture"
    assert "which is the floor" in laser_text(34, floor=True)
    assert laser_text(None) == "the laser sees nothing in range"
    # The motor board stops for either sensor; the phrase names the nearer reading.
    assert reason_phrase("obstacle", 90, 80, 700, laser_cm=12) == "stopped early: something 12 cm ahead"
    assert reason_phrase("obstacle", 90, 12, 700, laser_cm=40) == "stopped early: something 12 cm ahead"
    assert reason_phrase("obstacle", None, None, 0, laser_cm=10) == "didn't move: something 10 cm ahead"
    assert reason_phrase("obstacle", 14, 14, 0) == "didn't move: something 14 cm ahead"


# -- follow ------------------------------------------------------------------------------

PERSON = Detection("person", 0.9, 0.37, 0.1, 0.63, 0.9)  # 0.26 wide: about 1.2 m away


def test_laser_distance_needs_the_box_over_the_middle_and_agreement() -> None:
    t = FollowTuning()
    assert laser_distance(PERSON, 150, 120.0, 0.0, t) == pytest.approx(150)
    assert laser_distance(PERSON, 150, 120.0, 30.0, t) == pytest.approx(
        150 * 0.866, abs=0.1
    )  # across the floor
    assert laser_distance(PERSON, 300, 120.0, 0.0, t) is None  # the wall behind
    assert laser_distance(PERSON, 60, 120.0, 0.0, t) is None  # something in between
    aside = Detection("person", 0.9, 0.6, 0.1, 0.86, 0.9)
    assert laser_distance(aside, 120, 120.0, 0.0, t) is None
    assert laser_distance(PERSON, None, 120.0, 0.0, t) is None


def test_follow_keeps_its_distance_by_the_laser() -> None:
    settings = CarSettings()
    # By size the person is at the distance it keeps; the laser says 1.6 m.
    by_size = plan(PERSON, 300, settings, hfov_deg=81.0)
    assert by_size.vx == 0 and "width 0.26" in by_size.why
    by_laser = plan(PERSON, 300, settings, hfov_deg=81.0, laser_cm=160)
    assert by_laser.vx > 0 and "laser 160 cm" in by_laser.why
    close = plan(PERSON, 300, settings, hfov_deg=81.0, laser_cm=95)
    assert close.vx < 0 and "laser 95 cm" in close.why
    there = plan(PERSON, 300, settings, hfov_deg=81.0, laser_cm=125)
    assert there.vx == 0 and "about the right distance away (laser 125 cm)" in there.why
    # A reading that doesn't fit the person's size is ignored.
    assert plan(PERSON, 300, settings, hfov_deg=81.0, laser_cm=320).vx == 0


def test_follow_holds_for_something_close_either_sensor_sees() -> None:
    settings = CarSettings()
    far = Detection("person", 0.9, 0.45, 0.1, 0.55, 0.9)
    assert plan(far, 20, settings, hfov_deg=81.0).why == "hold: something is 20 cm ahead"


# -- the simulated UNO -------------------------------------------------------------------


def uno_facing_wall(gap_cm: float) -> SimUno:
    world = World.empty(physics=Physics(noise=0), seed=7)
    world.place_car(400 - 10 - gap_cm, 150, 0)
    return SimUno(world, now=0.0)


def test_the_simulated_laser() -> None:
    uno = uno_facing_wall(100)
    assert uno.laser() == 100
    uno.set_tilt(-40, now=1.0)
    assert uno.laser() == 18  # the floor
    uno.set_tilt(-5, now=2.0)
    assert uno.laser() == 100  # not looking down far enough to see the floor


def test_simulated_uno_stops_for_the_laser() -> None:
    uno = uno_facing_wall(100)
    uno.world.laser = lambda tilt: 10  # type: ignore[method-assign]  # something only the laser sees
    [done] = uno.move(1, 50, 0, 0, 1000, now=1.0)
    assert (done.reason, done.ms) == ("obstacle", 0)
    assert done.cm_start in (99, 100, 101)  # DONE's distances stay the ultrasonic's
    assert uno.move(2, -50, 0, 0, 1000, now=1.0) == []  # backing off isn't watched
    uno.stop(now=1.0)
    # Right after a tilt the laser doesn't count yet, then it does.
    uno.set_tilt(10, now=2.0)
    assert uno.move(3, 50, 0, 0, 1000, now=2.2) == []
    uno.host_frame(2.4)
    assert uno.tick(2.4) == []
    uno.host_frame(2.55)
    [stopped] = uno.tick(2.55)
    assert stopped.reason == "obstacle"


def test_simulated_uno_ignores_the_floor() -> None:
    uno = uno_facing_wall(100)
    uno.obst_cm = 20
    uno.set_tilt(-40, now=0.0)
    assert uno.laser() == 18
    assert uno.move(1, 50, 0, 0, 500, now=1.0) == []  # 18 cm of floor isn't an obstacle


# -- end to end ----------------------------------------------------------------------------


def facing_wall(gap_cm: float) -> World:
    world = plain_world()
    world.place_car(400 - 10 - gap_cm, 150, 0)
    return world


@pytest.mark.anyio
async def test_look_reports_the_laser(harness: Harness) -> None:
    await harness.connect(world=facing_wall(90))
    level = (await harness.robot.look("car-1", tilt=0)).data
    assert level["laser_cm"] == pytest.approx(90, abs=2)
    assert "laser_sees_floor" not in level
    assert f"The laser reads {level['laser_cm']} cm to the middle of the picture." in level["summary"]
    down = (await harness.robot.look("car-1", tilt=-40)).data
    assert (down["laser_cm"], down["laser_sees_floor"]) == (18, True)
    assert "which is the floor" in down["summary"]
    assert down["distance_cm"] == pytest.approx(90, abs=3)  # the ultrasonic doesn't tilt


@pytest.mark.anyio
async def test_move_reports_both_sensors(harness: Harness) -> None:
    await harness.connect(world=facing_wall(150))
    data = (await harness.robot.move("car-1", direction="forward", ms=500, speed=60)).data
    assert data["reason"] == "time"
    assert data["laser_before_cm"] == pytest.approx(150, abs=2)
    assert data["laser_after_cm"] == pytest.approx(150 - data["estimated_cm"], abs=5)
    assert f"Laser {data['laser_before_cm']} cm before, {data['laser_after_cm']} cm after." in data["summary"]


@pytest.mark.anyio
async def test_the_laser_alone_stops_a_forward_move(harness: Harness) -> None:
    car = await harness.connect(world=facing_wall(150))
    car.world.laser = lambda tilt: 10  # type: ignore[method-assign]  # something only the laser sees
    await asyncio.sleep(0.6)  # the laser counts 500 ms after boot (kLaserTiltSettleMs)
    data = (await harness.robot.move("car-1", direction="forward", ms=1000, speed=60)).data
    assert (data["reason"], data["ms"]) == ("obstacle", 0)
    assert data["result"] == "didn't move: something 10 cm ahead"
    assert data["distance_before_cm"] == pytest.approx(150, abs=3)
    back = (await harness.robot.move("car-1", direction="back", ms=300, speed=40)).data
    assert back["reason"] == "time"
