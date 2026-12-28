"""End to end: generate the synthetic demo board, route it, check it."""

import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

JOB = r"""
board = "demo.kicad_pcb"
output = "demo-routed.kicad_pcb"
layers = ["F.Cu", "In2.Cu", "B.Cu"]
grid = 0.05

[footprint.U1]
via_in_pad = "centre"

[class.data]
nets = ['^/D\d+$']
clearance = 0.15

[class.pairs]
nets = ['^/DQS\d+_[PN]$', '^/CK_[PN]$']
pair_suffix = ["_P", "_N"]
layers = ["F.Cu", "B.Cu"]

[[group]]
name = "byte0"
nets = ['^/D[0-7]$']
match_to = "/DQS0"
tolerance = 1.5
"""


@pytest.fixture(scope="module")
def routed(tmp_path_factory):
    d = tmp_path_factory.mktemp("demo")
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(d), "--bytes", "1"], check=True)
    (d / "job.toml").write_text(JOB)
    from mars.job import Job
    from mars.route import route
    job = Job(str(d / "job.toml"))
    summary = route(job, log=lambda *a: None)
    return d, summary


def test_everything_routed(routed):
    d, s = routed
    assert s["unrouted"] == []


def test_check_passes(routed):
    d, s = routed
    from mars.check import check
    from mars.job import Job
    rep = check(Job(str(d / "job.toml")), str(d / "demo-routed.kicad_pcb"))
    assert rep.ok, rep.text()
    assert not rep.items["corner"]


def test_kicad_drc_if_available(routed):
    pcbnew = pytest.importorskip("pcbnew")
    d, s = routed
    import shutil
    for ext in ("kicad_pro", "kicad_dru"):
        shutil.copy(d / ("demo." + ext), d / ("demo-routed." + ext))
    from mars.kicad_drc import run, summarise
    c, items = summarise(run(str(d / "demo-routed.kicad_pcb")), r"^/(D\d|DQS|CK)")
    bad = {k: v for k, v in c.items() if k[1] == "routed" and k[0] not in ("diff_pair_uncoupled_length_too_long",)}
    assert not bad, "\n".join(items)


def test_board_tuner_closes_groups(tmp_path):
    """Route without length passes, then match lengths on the finished board with `mars tune`."""
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    (tmp_path / "job.toml").write_text(JOB.replace('grid = 0.05', 'grid = 0.05\ntune_passes = 0'))
    from mars.job import Job
    from mars.route import route
    from mars.boardtune import tune_board
    from mars.check import check
    job = Job(str(tmp_path / "job.toml"))
    route(job, log=lambda *a: None)
    before = check(Job(str(tmp_path / "job.toml")), str(tmp_path / "demo-routed.kicad_pcb"))
    tune_board(Job(str(tmp_path / "job.toml")), str(tmp_path / "demo-routed.kicad_pcb"), str(tmp_path / "tuned.kicad_pcb"),
               log=lambda *a: None)
    after = check(Job(str(tmp_path / "job.toml")), str(tmp_path / "tuned.kicad_pcb"))
    assert len(after.items["length"]) <= len(before.items["length"])
    assert not after.items["length"], after.text()
    for k in ("clearance", "corner", "unconnected"):
        assert not after.items[k], after.text()


def test_delay_groups_in_ps(tmp_path):
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    (tmp_path / "job.toml").write_text(JOB.replace("tolerance = 1.5", "tolerance_ps = 10"))
    from mars.job import Job
    from mars.route import route
    from mars.check import check
    job = Job(str(tmp_path / "job.toml"))
    s = route(job, log=lambda *a: None)
    rep = check(Job(str(tmp_path / "job.toml")), str(tmp_path / "demo-routed.kicad_pcb"))
    assert not rep.items["length"], rep.text()
    assert "ps" in rep.stats["group byte0"]
