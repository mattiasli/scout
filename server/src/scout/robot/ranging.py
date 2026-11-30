"""The car's two forward distance sensors and what their readings mean.

* The ultrasonic sensor sits low on the front of the car. Its beam is wide, it hears the
  nearest thing that echoes and it can't tilt. In a furnished room it gets unreliable
  past about 1.2 m.
* The laser (a VL53L1X time-of-flight sensor) sits on the camera's tilt panel and points
  where the camera points, so it measures the distance to what is in the middle of the
  picture: to about 3 m, within 1-2 cm, over a cone about 27° across. Tilted down, it
  measures the floor.

The motor board stops a forward move when either sensor sees something closer than the
obstacle distance, except that a laser reading which can be the floor doesn't count
(``laser_sees_floor``), nor does one taken while the camera is still tilting.
"""

from __future__ import annotations

# What the laser reads off a bare floor at camera tilt settings -40, -30, -20, -10 and 0
# (the tilt sweep on 2026-11-30, sensor about 11 cm above the floor), with straight lines
# in between. Above level it doesn't see the floor. The UNO firmware has the same table
# and the same integer arithmetic (laserSeesFloor in firmware/scout_uno/src/core/laser.cpp);
# the two must match.
LASER_FLOOR_TILTS = (-40, -30, -20, -10, 0)
LASER_FLOOR_CM = (18, 24, 34, 56, 150)


def laser_floor_cm(tilt: int | None) -> int | None:
    """Roughly what the laser reads off the floor at this tilt setting, or None when the
    camera looks level or up (an unknown tilt counts as level)."""
    if tilt is None or tilt > 0:
        return None
    steps = max(-40, tilt) + 40
    i, rem = divmod(steps, 10)
    floor = LASER_FLOOR_CM[i]
    if i < len(LASER_FLOOR_CM) - 1:
        floor += (LASER_FLOOR_CM[i + 1] - floor) * rem // 10
    return floor


def laser_sees_floor(laser_cm: int, tilt: int | None) -> bool:
    """The motor board's rule for whether a laser reading can be the floor: at least 3/4
    of the way to where the floor would be at this tilt. It only has to decide whether a
    reading is too close, so readings far past the floor count too; the server uses
    ``laser_reads_floor`` to describe them."""
    floor = laser_floor_cm(tilt)
    return floor is not None and laser_cm * 4 >= floor * 3


def laser_reads_floor(laser_cm: int, tilt: int | None) -> bool:
    """Whether the server takes a laser reading for the floor: the camera looks down and
    the reading is about where the floor would be, from 3/4 to 3/2 of it. Further than
    that, the top of the cone has reached past the floor to something standing. With the
    camera level, a reading is never taken for the floor: a bare floor reads about 150 cm
    then, which is also a normal distance to a person."""
    floor = laser_floor_cm(tilt)
    if tilt is None or tilt >= 0 or floor is None:
        return False
    return floor * 3 <= laser_cm * 4 <= floor * 6


def laser_ahead(laser_cm: int | None, tilt: int | None) -> int | None:
    """The laser's reading if it is something in front of the car, not the floor."""
    if laser_cm is None or laser_cm <= 0 or laser_reads_floor(laser_cm, tilt):
        return None
    return laser_cm


def nearest_ahead(cm: int | None, laser_cm: int | None, tilt: int | None) -> int | None:
    """The closest thing either sensor sees in front (a laser reading of the floor
    doesn't count), or None if neither sees anything."""
    seen = [v for v in (cm, laser_ahead(laser_cm, tilt)) if v is not None]
    return min(seen) if seen else None


def object_distance(cm: int | None, laser_cm: int | None, tilt: int | None) -> tuple[int | None, str | None]:
    """The distance to the object in the middle of the picture and which sensor gave it.

    The laser is the more precise of the two and measures what the camera looks at, so it
    wins, unless it reads much further than the ultrasonic: then the object is probably low
    and the laser looks over it at whatever is behind."""
    laser = laser_ahead(laser_cm, tilt)
    if laser is not None and (cm is None or laser * 10 <= cm * 13):
        return laser, "laser"
    if cm is not None:
        return cm, "ultrasonic"
    return None, None
