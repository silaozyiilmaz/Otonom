"""Otomatik testler:  python -m pytest -q"""
import glob
import os
import sys

import pytest
from shapely.geometry import LineString, Point

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from src.geometry import load_mission, mission_from_dict  # noqa: E402
from src.planner import find_optimal_angle, plan_mission  # noqa: E402
from src.random_scenarios import random_mission  # noqa: E402

SCENARIOS = sorted(glob.glob(os.path.join(os.path.dirname(__file__), "..", "scenarios", "*.json")))
PARAMS = {"swath_width": 10, "drone_speed": 5, "turn_cost_sec": 3}


def mk(area, nfz=(), holes=None, **params):
    return mission_from_dict({"name": "t", "area_polygon": area, "area_holes": holes,
                              "no_fly_zones": list(nfz), "parameters": {**PARAMS, **params}})


@pytest.mark.parametrize("path", SCENARIOS, ids=lambda p: os.path.basename(p))
@pytest.mark.parametrize("angle", [0, 37, 90, 135])
def test_scenarios_safe_and_covered(path, angle):
    m = load_mission(path)
    r = plan_mission(m, angle)
    assert r.nfz_violation_m < 1e-3, "rota yasak bölgeye girmemeli"
    assert r.outside_violation_m < 1e-3, "rota alan dışına çıkmamalı"
    assert r.coverage_ratio_pct > 90.0
    if m.no_fly_zones:
        assert r.min_clearance_m >= m.safety_margin - 1e-2, "güvenlik payı korunmalı"


@pytest.mark.parametrize("path", SCENARIOS, ids=lambda p: os.path.basename(p))
def test_waypoints_inside_flyable_area(path):
    m = load_mission(path)
    zone = m.flyable_area.buffer(1e-2)
    for wp in plan_mission(m).waypoints:
        assert zone.covers(Point(wp))


def test_rectangle_exact_metrics():
    # 120x60, w=10 -> 6 satır x 120 m + 5 geçiş x 10 m = 770 m, 10 dönüş
    r = plan_mission(mk([[0, 0], [120, 0], [120, 60], [0, 60]]), 0)
    assert r.total_distance_m == pytest.approx(770.0)
    assert r.num_turns == 10
    assert r.estimated_time_sec == pytest.approx(770 / 5 + 10 * 3)
    assert r.coverage_ratio_pct == pytest.approx(100.0)


def test_dividing_nfz_gives_two_sorties_without_violation():
    m = mk([[0, 0], [100, 0], [100, 60], [0, 60]], nfz=[[[45, -5], [55, -5], [55, 65], [45, 65]]])
    r = plan_mission(m, 0)
    assert r.num_sorties == 2
    assert r.is_safe
    assert any("ayrık" in w for w in r.warnings)


def test_cells_beat_naive_on_concave():
    m = mk([[0, 0], [100, 0], [100, 100], [70, 100], [70, 30], [30, 30], [30, 100], [0, 100]])
    cells = plan_mission(m, 0, method="cells")
    naive = plan_mission(m, 0, method="naive")
    assert cells.num_cells >= 3
    assert cells.total_distance_m < naive.total_distance_m


def test_optimal_angle_prefers_long_side():
    # Dar-uzun alanda uzun kenara paralel tarama (0°) en az dönüşü verir
    best, results = find_optimal_angle(mk([[0, 0], [200, 0], [200, 30], [0, 30]]), step_deg=15)
    assert best.scan_angle_deg == pytest.approx(0.0)
    assert best.estimated_time_sec <= min(r.estimated_time_sec for r in results) + 1e-6


def test_area_holes_are_avoided():
    m = mk([[0, 0], [100, 0], [100, 100], [0, 100]], holes=[[[30, 30], [70, 30], [70, 70], [30, 70]]])
    r = plan_mission(m, 0)
    assert r.is_safe
    hole_inner = m.area.envelope.difference(m.area).buffer(-1e-3)
    assert all(LineString(s).intersection(hole_inner).length < 1e-3 for s in r.sorties)


def test_narrow_area_single_pass():
    r = plan_mission(mk([[0, 0], [100, 0], [100, 4], [0, 4]]), 0)
    assert len(r.sweep_segments) == 1 and r.num_turns == 0


@pytest.mark.parametrize("bad, msg", [
    ({"area_polygon": [[0, 0], [10, 10], [10, 0], [0, 10]]}, "geçersiz"),          # kendini kesen
    ({"area_polygon": [[0, 0], [1, 1]]}, "en az 3"),
    ({"area_polygon": [[0, 0], [10, 0], [10, 10]], "no_fly_zones": [[[-5, -5], [20, -5], [20, 20], [-5, 20]]]}, "uçulabilir alan yok"),
])
def test_invalid_inputs_raise(bad, msg):
    data = {"name": "bad", "parameters": PARAMS, **bad}
    with pytest.raises(ValueError, match=msg):
        mission_from_dict(data)


def test_negative_swath_rejected():
    with pytest.raises(ValueError):
        mk([[0, 0], [10, 0], [10, 10]], swath_width=-1)


def test_battery_budget_splits_sorties():
    m = mk([[0, 0], [300, 0], [300, 200], [0, 200]], battery_sec=300)
    r = plan_mission(m, 0)
    assert r.battery_sorties >= 2


@pytest.mark.parametrize("seed", range(2026, 2046))
def test_random_missions_are_safe(seed):
    m = mission_from_dict(random_mission(seed))
    r = plan_mission(m, (seed * 23) % 180)
    assert r.is_safe
    assert r.coverage_ratio_pct > 85.0


def test_random_generator_is_deterministic():
    assert random_mission(7) == random_mission(7)
