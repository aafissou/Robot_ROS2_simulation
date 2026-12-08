"""Tests unitaires de la logique pure (sans ROS) : pytest test/"""
import math

import pytest

from robot_sim.control import (avoidance_command, goal_command, nearest_obstacle,
                               normalize_angle, sector_min, yaw_from_quaternion)

INC = math.radians(1.0)
A_MIN = -math.pi


def make_scan(default=5.0, **at_degrees):
    """Scan 360 points (−180° … +179°) avec des valeurs imposées par angle."""
    ranges = [default] * 360
    for key, value in at_degrees.items():
        deg = int(key.replace('m', '-').lstrip('d'))
        ranges[deg + 180] = value
    return ranges


@pytest.mark.parametrize('angle, expected', [
    (0.0, 0.0), (3 * math.pi, math.pi), (-3 * math.pi / 2, math.pi / 2),
])
def test_normalize_angle(angle, expected):
    assert normalize_angle(angle) == pytest.approx(expected)


def test_yaw_from_quaternion():
    yaw = 0.7
    assert yaw_from_quaternion(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)) \
        == pytest.approx(yaw)


def test_nearest_obstacle_ignores_invalid_values():
    ranges = make_scan(d30=1.2, dm90=0.05)
    ranges[0] = math.inf
    ranges[1] = math.nan
    dist, angle = nearest_obstacle(ranges, A_MIN, INC, 0.12, 8.0)
    assert dist == pytest.approx(1.2)
    assert math.degrees(angle) == pytest.approx(30.0)


def test_nearest_obstacle_none_when_empty():
    assert nearest_obstacle([math.inf] * 10, A_MIN, INC, 0.12, 8.0) is None


def test_sector_min():
    ranges = make_scan(d10=0.8, d60=0.4)
    assert sector_min(ranges, A_MIN, INC, 0.12, 8.0, -0.6, 0.6) == pytest.approx(0.8)
    assert sector_min(ranges, A_MIN, INC, 0.12, 8.0, 0.6, 1.6) == pytest.approx(0.4)


def test_avoidance_free_path_goes_straight():
    assert avoidance_command(3.0, 3.0, 3.0, 0.7, 0.35, 0.25, 0.8) == (0.25, 0.0, 'AVANCE')


def test_avoidance_turns_toward_free_side():
    v, w, state = avoidance_command(0.5, 0.6, 2.0, 0.7, 0.35, 0.25, 0.8)
    assert state == 'CONTOURNE' and 0 < v < 0.25 and w < 0


def test_avoidance_stops_when_too_close():
    v, w, state = avoidance_command(0.2, 2.0, 0.5, 0.7, 0.35, 0.25, 0.8)
    assert (v, state) == (0.0, 'ARRET') and w > 0


def test_goal_command_aligned_moves_forward():
    v, w, dist, err = goal_command(2.0, 0.0, 0.0, 0.5, 1.5, 0.3, 1.0)
    assert v == pytest.approx(0.3) and w == pytest.approx(0.0) and dist == 2.0


def test_goal_command_behind_turns_in_place():
    v, w, _, err = goal_command(-1.0, 0.1, 0.0, 0.5, 1.5, 0.3, 1.0)
    assert v == 0.0 and w == pytest.approx(1.0) and err > 0


# --- Machine à états Navigator ------------------------------------------------
from robot_sim.control import AVOID, ESCAPE, GO, Navigator, REACHED  # noqa: E402

FAR = 5.0


def test_navigator_goes_to_goal_when_free():
    nav = Navigator(goal=(2.0, 0.0))
    v, w, dist = nav.step(0, 0, 0, FAR, FAR, FAR, t=0.0)
    assert nav.state == GO and v > 0 and dist == pytest.approx(2.0)


def test_navigator_avoid_then_escape_then_go():
    nav = Navigator(goal=(5.0, 0.0), escape_time=1.0)
    _, w, _ = nav.step(0, 0, 0, 0.5, 2.0, 0.6, t=0.0)
    assert nav.state == AVOID and w > 0          # tourne à gauche, plus dégagé
    v, w, _ = nav.step(0, 0, 0.5, FAR, FAR, FAR, t=0.1)
    assert nav.state == ESCAPE and v > 0 and w == 0.0
    nav.step(0, 0, 0.5, FAR, FAR, FAR, t=0.6)
    assert nav.state == ESCAPE
    nav.step(0, 0, 0.5, FAR, FAR, FAR, t=1.2)
    assert nav.state == GO


def test_navigator_keeps_turn_side_during_avoidance():
    nav = Navigator(goal=(5.0, 0.0))
    nav.step(0, 0, 0, 0.5, 2.0, 0.6, t=0.0)
    _, w, _ = nav.step(0, 0, 0, 0.5, 0.6, 2.0, t=0.1)  # le côté libre change
    assert w > 0                                        # mais on garde le sens


def test_navigator_stops_at_goal():
    nav = Navigator(goal=(1.0, 0.0), tolerance=0.15)
    v, w, _ = nav.step(0.9, 0.0, 0.0, 0.3, FAR, FAR, t=0.0)
    assert nav.state == REACHED and (v, w) == (0.0, 0.0)
