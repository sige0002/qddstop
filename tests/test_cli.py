import csv
import json
from pathlib import Path

import pytest

from qddstop import load_scene
from qddstop.cli import main
from qddstop.scene import copy_example

ROOT = Path(__file__).resolve().parents[1]


def test_inspect_output_has_order_and_units(capsys):
    assert main(["inspect", str(ROOT / "examples/pendulum.urdf")]) == 0
    spec = json.loads(capsys.readouterr().out)
    assert spec["joint_order"] == ["hinge"] and spec["unit"] == ["rad"]


def test_demo_exports_valid_csv_and_json(tmp_path):
    assert main(["demo", "--out", str(tmp_path), "--no-sweep"]) == 0
    result = json.loads((tmp_path / "summary.json").read_text())
    assert result["methods"]["brake"]["fault"] is None
    traces = list(csv.reader((tmp_path / "brake.csv").open()))
    assert traces[-1][1] == "end" and traces[-1][4] == ""
    assert len({len(row) for row in traces}) == 1
    states = list(csv.reader((tmp_path / "positions.csv").open()))
    assert states[0] == ["time", *result["joints"]]
    assert len(states) == len(traces) == 352
    assert (tmp_path / "report.html").is_file()
    assert main(["run", str(tmp_path / "openarm.json"), "--out", str(tmp_path / "copy")]) == 0
    assert (tmp_path / "copy/brake.csv").read_bytes() == (tmp_path / "brake.csv").read_bytes()


def test_fault_does_not_return_success(tmp_path):
    assert (
        main(
            [
                "demo",
                "--out",
                str(tmp_path),
                "--speed-scale",
                "2",
                "--delay-ms",
                "0",
                "--no-compare",
                "--no-sweep",
            ]
        )
        == 1
    )
    result = json.loads((tmp_path / "summary.json").read_text())
    assert result["methods"]["brake"]["fault"] == "absorption_budget"
    rows = list(csv.reader((tmp_path / "brake.csv").open()))
    assert len(rows) == 2 and rows[1][1:3] == ["fault", "absorption_budget"]


def test_scene_order_and_unsafe_labels(tmp_path):
    p = copy_example(tmp_path)
    data = json.loads(p.read_text())
    data["joint_order"].reverse()
    p.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="joint_order"):
        load_scene(p)
    data["joint_order"].reverse()
    data["title"] = "</script><em>raw markup</em>"
    p.write_text(json.dumps(data))
    assert main(["run", str(p), "--out", str(tmp_path)]) == 0
    assert data["title"] not in (tmp_path / "report.html").read_text()
    assert main(["demo", "--out", str(tmp_path)]) == 2
    assert data == json.loads(p.read_text())


def test_strict_scene_parser(tmp_path):
    p = copy_example(tmp_path)
    data = json.loads(p.read_text())
    data["derating"] = 0.1
    p.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="unknown scene"):
        load_scene(p)
    p.write_text('{"dt":0.01,"dt":0.001}')
    with pytest.raises(ValueError, match="duplicate"):
        load_scene(p)


def test_run_cannot_replace_input_scene_with_summary(tmp_path):
    scene = copy_example(tmp_path).rename(tmp_path / "summary.json")
    before = scene.read_bytes()
    assert main(["run", str(scene), "--out", str(tmp_path)]) == 2
    assert scene.read_bytes() == before


def test_scan_exports_early_limit_fault_at_observed_time(tmp_path, capsys):
    raw = json.loads((ROOT / "examples/pendulum.json").read_text())
    raw.update(
        urdf=str(ROOT / "examples/pendulum.urdf"),
        dt=0.01,
        delay=0.01,
        substeps=64,
        q=[2.7999],
        v=[0.09],
        previous_tau=[-5.0],
    )
    src = tmp_path / "scene.json"
    src.write_text(json.dumps(raw))
    assert main(["run", str(src), "--out", str(tmp_path)]) == 1
    assert "plant_joint_position at 1.40625 ms (substep 9/64)" in capsys.readouterr().out
    log = tmp_path / "log.csv"
    log.write_text("time,q.hinge,v.hinge,tau.hinge\n42,2.7999,.09,-5\n")
    assert main(["scan", str(src), str(log), "--use-tau", "--out", str(tmp_path)]) == 1
    with (tmp_path / "scan.csv").open() as stream:
        row = next(csv.DictReader(stream))
    assert float(row["time"]) == 42
    stats = json.loads((tmp_path / "summary.json").read_text())["methods"]["brake"]
    for result in (row, stats):
        assert result["fault"] == "plant_joint_position"
        assert int(result["fault_substep"]) == 9 and int(result["substeps"]) == 64
        assert float(result["end_s"]) == pytest.approx(0.00140625)
    with (tmp_path / "brake.csv").open() as stream:
        delay, end = csv.DictReader(stream)
    assert delay["mode"] == "delay" and float(delay["tau.hinge"]) == -5
    assert end["mode"] == "fault" and end["tau.hinge"] == ""
    assert float(end["q.hinge"]) > 2.8 and float(end["time"]) == stats["end_s"]
