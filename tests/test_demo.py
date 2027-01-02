"""End to end: generate the synthetic demo board, route it, check it."""

import os
import re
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
    # every member below its window is brought in. One that is above needs the strobe pair to grow,
    # and a pair has room for a few millimetres of meander at most: such a member may remain
    for item in after.items["length"]:
        m = re.search(r": ([\d.]+) mm, target ([\d.]+)", item)
        assert m and float(m.group(1)) > float(m.group(2)), after.text()
    assert len(after.items["length"]) <= 1, after.text()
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


def test_inline_lengths_and_soft_spacing(tmp_path):
    """Delay targets inside the negotiation, with crosstalk spacing as a cost."""
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    job = JOB.replace('grid = 0.05', 'grid = 0.05\ntune_mode = "inline"\nspacing_mode = "soft"')
    job += '\n[[spacing]]\nbetween = ["data", "pairs"]\ngap = 0.3\n'
    (tmp_path / "job.toml").write_text(job)
    from mars.job import Job
    from mars.route import route
    from mars.check import check
    s = route(Job(str(tmp_path / "job.toml")), log=lambda *a: None)
    assert s["unrouted"] == []
    rep = check(Job(str(tmp_path / "job.toml")), str(tmp_path / "demo-routed.kicad_pcb"))
    for k in ("clearance", "corner", "unconnected", "length"):
        assert not rep.items[k], rep.text()


def test_swapped_pairs_route_with_swap_vias(tmp_path):
    """P and N on opposite sides at the two ends: the pairs still route, clean and within skew."""
    d = tmp_path
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(d), "--bytes", "1",
                    "--swap-pairs"], check=True)
    (d / "job.toml").write_text(JOB)
    from mars.check import check
    from mars.job import Job
    from mars.route import route
    s = route(Job(str(d / "job.toml")), log=lambda *a: None)
    assert s["unrouted"] == []
    rep = check(Job(str(d / "job.toml")), str(d / "demo-routed.kicad_pcb"))
    # what this test is about: the swapped pairs are routed, clean, connected and within skew.
    # (Whether every data net then finds room for its meanders depends on the route found.)
    for k in ("clearance", "corner", "unconnected", "skew", "width"):
        assert not rep.items[k], rep.text()


def test_settle_mode(tmp_path):
    """Length changes one object at a time, from conflict-free states only."""
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    job = JOB.replace('grid = 0.05', 'grid = 0.05\ntune_mode = "inline"\nlength_clean = 30\nlength_margin = 0.05')
    (tmp_path / "job.toml").write_text(job)
    from mars.job import Job
    from mars.route import route
    from mars.check import check
    s = route(Job(str(tmp_path / "job.toml")), log=lambda *a: None)
    assert s["unrouted"] == []
    rep = check(Job(str(tmp_path / "job.toml")), str(tmp_path / "demo-routed.kicad_pcb"))
    for k in ("clearance", "corner", "unconnected", "length"):
        assert not rep.items[k], rep.text()


PAIRS_ONLY = r"""
board = "demo.kicad_pcb"
output = "pairs.kicad_pcb"
layers = ["F.Cu", "In2.Cu", "B.Cu"]
grid = 0.05
reserve_vias = ['^/D\d+$']

[footprint.U1]
via_in_pad = "centre"

[class.pairs]
nets = ['^/DQS\d+_[PN]$', '^/CK_[PN]$']
pair_suffix = ["_P", "_N"]
layers = ["F.Cu", "B.Cu"]

# the bus of the next job cannot be shorter than its longest direct route: give the strobe room now
[[group]]
name = "dqs"
nets = ['^/DQS0$']
target = 37.0
tolerance = 0.5
"""

DATA_ONLY = r"""
board = "pairs.kicad_pcb"
project = "demo.kicad_pro"
dru = "demo.kicad_dru"
output = "demo-routed.kicad_pcb"
layers = ["F.Cu", "In2.Cu", "B.Cu"]
grid = 0.05

[footprint.U1]
via_in_pad = "centre"

[class.data]
nets = ['^/D\d+$']
clearance = 0.15

[[group]]
name = "byte0"
nets = ['^/D[0-7]$']
match_to = "/DQS0_P"
tolerance = 2.0
"""


def test_two_jobs_then_deskew(tmp_path):
    """Pairs in one job, the bus in the next (matched to copper the first job left), then `mars deskew`."""
    d = tmp_path
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(d), "--bytes", "1"], check=True)
    (d / "pairs.toml").write_text(PAIRS_ONLY)
    (d / "data.toml").write_text(DATA_ONLY)
    (d / "job.toml").write_text(JOB)
    from mars.boardtune import deskew_board
    from mars.check import check
    from mars.job import Job
    from mars.route import route
    assert route(Job(str(d / "pairs.toml")), log=lambda *a: None)["unrouted"] == []
    assert route(Job(str(d / "data.toml")), log=lambda *a: None)["unrouted"] == []
    rep = check(Job(str(d / "data.toml")), str(d / "demo-routed.kicad_pcb"))
    for k in ("clearance", "corner", "unconnected", "length"):
        assert not rep.items[k], rep.text()
    deskew_board(Job(str(d / "job.toml")), str(d / "demo-routed.kicad_pcb"), str(d / "deskewed.kicad_pcb"), limit=0.02,
           log=lambda *a: None)
    whole = check(Job(str(d / "job.toml")), str(d / "deskewed.kicad_pcb"))
    for k in ("clearance", "corner", "unconnected", "skew"):
        assert not whole.items[k], whole.text()


def test_seeds_keep_the_best_board(tmp_path):
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    (tmp_path / "job.toml").write_text(JOB)
    env = dict(os.environ, PYTHONPATH=ROOT)
    r = subprocess.run([sys.executable, "-m", "mars", "route", str(tmp_path / "job.toml"), "--seeds", "2", "--parallel", "2"],
                       capture_output=True, text=True, env=env)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "kept seed" in r.stdout
    assert (tmp_path / "demo-routed.kicad_pcb").exists()


def test_lengths_after_completion_and_checkpoint(tmp_path):
    """length_start = "settled": complete the board first, then bring the windows in. The core
    leaves a checkpoint and a log behind, and a run can go on from the checkpoint."""
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    job = JOB.replace('grid = 0.05', 'grid = 0.05\ntune_mode = "inline"\nlength_clean = 30\nlength_start = "settled"')
    (tmp_path / "job.toml").write_text(job)
    from mars.job import Job
    from mars.route import route
    from mars.check import check
    wd = str(tmp_path / "work")
    s = route(Job(str(tmp_path / "job.toml")), workdir=wd, log=lambda *a: None)
    assert s["unrouted"] == []
    rep = check(Job(str(tmp_path / "job.toml")), str(tmp_path / "demo-routed.kicad_pcb"))
    for k in ("clearance", "corner", "unconnected", "length"):
        assert not rep.items[k], rep.text()
    assert os.path.exists(os.path.join(wd, "checkpoint.txt"))
    assert "best state" in open(os.path.join(wd, "core.log")).read()
    os.remove(str(tmp_path / "demo-routed.kicad_pcb"))
    s = route(Job(str(tmp_path / "job.toml")), workdir=wd, log=lambda *a: None, checkpoint=True)
    assert s["unrouted"] == []
    assert os.path.exists(str(tmp_path / "demo-routed.kicad_pcb"))


def test_via_clearance_and_length_fill(tmp_path):
    """`via_clearance`: two vias never closer than it, on any layer. `length_fill`: members may
    end the negotiation below their window; the board tuner then brings them in."""
    import itertools
    import math
    subprocess.run([sys.executable, os.path.join(ROOT, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    job = JOB.replace('grid = 0.05', 'grid = 0.05\ntune_mode = "inline"\nlength_clean = 30\nlength_fill = 1.0')
    job += '\n[defaults]\nvia_clearance = 0.3\n'
    (tmp_path / "job.toml").write_text(job)
    from mars.board import Board
    from mars.boardtune import tune_board
    from mars.check import check
    from mars.job import Job
    from mars.route import route
    s = route(Job(str(tmp_path / "job.toml")), log=lambda *a: None)
    assert s["unrouted"] == []
    b = Board(str(tmp_path / "demo-routed.kicad_pcb"))
    vias = [v for v in b.vias if v.net.startswith("/D")]
    assert len(vias) > 4
    for v, w in itertools.combinations(vias, 2):
        if v.net != w.net and not (v.net[-2:] in ('_P', '_N') and v.net[:-2] == w.net[:-2]):       # (P and N of a pair keep the pair's own via spacing)
            assert math.hypot(v.x - w.x, v.y - w.y) - (v.size + w.size) / 2 >= 0.3 - 1e-6, (v.net, w.net)
    tune_board(Job(str(tmp_path / "job.toml")), str(tmp_path / "demo-routed.kicad_pcb"), str(tmp_path / "tuned.kicad_pcb"),
               log=lambda *a: None)
    rep = check(Job(str(tmp_path / "job.toml")), str(tmp_path / "tuned.kicad_pcb"))
    for k in ("clearance", "corner", "unconnected"):
        assert not rep.items[k], rep.text()
    for item in rep.items["length"]:          # as in test_board_tuner_closes_groups: nothing is left below
        m = re.search(r": ([\d.]+) mm, target ([\d.]+)", item)
        assert m and float(m.group(1)) > float(m.group(2)), rep.text()
