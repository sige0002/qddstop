from dataclasses import replace

import pytest

from qddstop import scan
from qddstop.cli import main
from qddstop.scene import copy_example


def test_scan_by_name_reports_joint_room_fault_and_preserves_row(tmp_path, pendulum):
    path = tmp_path / "telemetry.csv"
    path.write_text(
        "v.hinge,time,extra,q.hinge\n-.3,54.4,hi,1.1\n.7,54.5,hi,2.799\n-.9,54.6,hi,1.3\n"
    )
    result = scan(replace(pendulum, delay=0), path)
    assert result.flagged == 1 and result.selected == 1
    assert result.trace.fault == "joint_room"
    assert result.rows[1]["time"] == 54.5
    assert scan(pendulum, path, stride=2).flagged == 0


def test_scan_reads_logged_torque_only_when_requested(tmp_path, pendulum):
    path = tmp_path / "telemetry.csv"
    path.write_text("q.hinge,v.hinge,tau.hinge,time\n1.,-.3,0.,12.4\n")
    with_torque = scan(pendulum, path, use_tau=True).trace
    without_torque = scan(pendulum, path).trace
    assert with_torque.tau[0, 0] == 0.0
    assert without_torque.tau[0, 0] != 0.0
    assert with_torque.q[1, 0] < without_torque.q[1, 0]


def test_scan_roundtrip_output(tmp_path, arm):
    src = copy_example(tmp_path)
    csv = tmp_path / "record.csv"
    arm.run().write_csv(csv)
    out = tmp_path / "scan"
    assert (
        main(["scan", str(src), str(csv), "--stride", "175", "--out", str(out), "--use-tau"]) == 0
    )
    assert len((out / "scan.csv").read_text().splitlines()) == 3
    assert (out / "report.html").is_file()


@pytest.mark.parametrize("name", ["brake.csv", "positions.csv", "scan.csv"])
def test_scan_cannot_overwrite_its_log(tmp_path, arm, name):
    scene = copy_example(tmp_path)
    log = tmp_path / name
    arm.run().write_csv(log)
    before = log.read_bytes()
    assert main(["scan", str(scene), str(log), "--out", str(tmp_path)]) == 2
    assert log.read_bytes() == before
    assert not (tmp_path / "report.html").exists()


@pytest.mark.parametrize(
    "raw",
    [
        "time,q.hinge\n0,0\n",
        "time,q.hinge,v.hinge\n0,0,1\n0,1,0\n",
        "time,q.hinge,v.hinge\n0,0,1\n1,nan,0\n",
        "time,q.hinge,v.hinge\n0,0\n",
        "time,q.hinge,v.hinge\n0,0,test\n",
        "time,q.hinge,v.hinge\n",
        "time,q.hinge,v.hinge,time\n0,1,2,3\n",
    ],
)
def test_malformed_logs_do_not_skip_validation(tmp_path, pendulum, raw):
    path = tmp_path / "bad.csv"
    path.write_text(raw)
    with pytest.raises(ValueError):
        scan(pendulum, path, stride=10)
