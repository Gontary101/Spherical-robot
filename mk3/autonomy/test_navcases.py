"""Small deterministic tests for the seeded navigation suite."""
import hashlib
import json

import numpy as np
import pytest

import bench
import navcases
import navworlds


@pytest.mark.parametrize("name,start,goal,geo,prior", [
    ("clutter", (1.65, 5.35), (3.55, 2.55), 3.5870057685, "f6b4817902bf5c06"),
    ("maze", (4.55, 2.45), (6.35, -0.65), 3.8455844123, "00689ad4e1fbbea9"),
    ("rooms, 1.0 m doors", (-4.95, 0.35), (-4.25, 5.75), 6.1870057685, "80a8585b124db7d0"),
    ("everything at once", (1.65, 0.15), (-5.55, 5.25), 10.6053823869, "116d3a24a97a305f"),
    ("slope 12 deg", (0.35, -6.95), (-3.55, -6.35), 6.1526911935, "fda24d5fbbf521fa"),
])
def test_reference_layout(name, start, goal, geo, prior):
    # Captured from the earlier sampler, independent of navigation outcomes.
    w = navworlds.make(name, 0)
    np.testing.assert_allclose(w.start, start, atol=1e-12)
    np.testing.assert_allclose(w.goal, goal, atol=1e-12)
    assert w.geo0 == pytest.approx(geo, abs=1e-9)
    assert w.hmap[200, 225] == pytest.approx(0.03036565751135, abs=1e-10)
    assert hashlib.sha256(w.prior["occ"].tobytes()).hexdigest()[:16] == prior
    assert w.Rs[2, 2] == pytest.approx(np.cos(np.radians(12)) if name.startswith("slope") else 1)
    if name == "everything at once":
        np.testing.assert_allclose(w.faults["lidar_sector"], (-0.8972610167828727, 0.531891411909146))
        assert w.yaw == pytest.approx(-2.609186621957)


def test_all_presets():
    names = sum(bench.SETS.values(), [])
    assert len(names) == len(set(names)) == 20
    for name in names:
        w = navworlds.make(name, 4, 100)
        assert w.scenario == name and w.ep == 4 and len(w.statics) >= 4
        if name == "maze, no map":
            assert w.prior is None
        if name == "depth camera dead":
            assert w.faults["depth_blackout"]
    with pytest.raises(KeyError):
        navworlds.make("typo", 0)


def test_people_stay_at_spawn_when_selecting_a_target():
    w = navworlds.make("crowd of 12", 0)
    assert len(w.peds.dyn) == 12
    first = w.peds.step(0.02, w.start)
    np.testing.assert_array_equal(first, [p["pos"] for p in w.peds.specs])
    for _ in range(149):
        xyz = w.peds.step(0.02, w.start)
    np.testing.assert_allclose(xyz[0], (-0.06849066, -3.00547198, 0.80127847), atol=1e-8)
    np.testing.assert_allclose(w.peds.dyn[0]["target"], (-4.05, 6.65))


def test_wrench_sample():
    stream = navcases.Disturbance(70005)
    for _ in range(608):
        f = stream.step()
    np.testing.assert_allclose(f, (-23.22855124, 50.71703879, 0, 0, 0, 5.65681728), atol=1e-8)


@pytest.mark.parametrize("asset", ["control/arm_air.npz", "sim/arm_shapes.json"])
def test_run_identity(asset, monkeypatch):
    from pathlib import Path
    read = Path.read_bytes
    monkeypatch.setattr(Path, "read_bytes", lambda p: read(p) + (b"x" if p.as_posix().endswith(asset) else b""))
    assert bench.code_id() != bench.CODE


@pytest.mark.parametrize("change", [{}, {"tread": "low"}, {"cam_off": 0.1}, {"mount": [0., 0.]},
                                    {"kerb_mm": 50}, {"ramp_rules": False}, {"model": "historical"}])
def test_report_scope(tmp_path, monkeypatch, capsys, change):
    monkeypatch.setattr(bench.paths, "OUT", str(tmp_path))
    monkeypatch.setattr(bench, "SETTINGS", bench.DEFAULTS.copy())
    baseline = bench.code_id()
    bench.SETTINGS.update(change)
    monkeypatch.setattr(bench, "CODE", bench.code_id())
    assert (bench.CODE != baseline) == bool(change)
    source = tmp_path / "input.json"
    score = tmp_path / "score_nav.json"
    report = tmp_path / "bench_nav.json"
    score.write_text("earlier")
    record = dict(seed0=7000, prior=True, camera="final", code=bench.CODE, settings=bench.SETTINGS,
                  kerb_mm=bench.SETTINGS["kerb_mm"], physics="full", ramp_rules=bench.SETTINGS["ramp_rules"],
                  success=False, failure="timeout", time=60.0)
    rows = [dict(record, scenario=name, ep=i) for name in bench.STANDARD for i in range(32)]
    source.write_text(json.dumps(rows))
    bench.report([source])
    result = json.loads(report.read_text())
    assert result["score_eligible"] == (not change)
    if change:
        assert score.read_text() == "earlier"
        assert result["score_status"] == "unchanged"
        assert "no score written" in capsys.readouterr().err
        return
    assert result["score_status"] == "written"
    assert json.loads(score.read_text())["nav_timeouts"] == 416
    previous = score.read_bytes()
    source.write_text(json.dumps(rows[:-1]))
    bench.report([source])
    assert score.read_bytes() == previous
    assert not json.loads(report.read_text())["score_eligible"]
    assert "earlier report" in capsys.readouterr().err
    partial = report.read_bytes()
    for bad in ([dict(rows[0], physics="kinematic")], [rows[0], dict(rows[1], code="other")],
                [dict(rows[0], code="other")], [dict(rows[0], settings={})],
                [rows[0], dict(rows[0], time=10.0)]):
        source.write_text(json.dumps(bad))
        with pytest.raises(SystemExit):
            bench.report([source])
        assert score.read_bytes() == previous and report.read_bytes() == partial
