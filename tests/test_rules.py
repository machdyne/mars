from mars import rules


DRU = """(version 1)
(rule "neck"
  (condition "A.NetClass == 'DATA' && A.intersectsCourtyard('U1')")
  (constraint track_width (min 0.1mm))
  (constraint clearance (min 0.1mm)))
(rule "pairs"
  (condition "A.inDiffPair('/DQS*') || A.inDiffPair('/CK')")
  (constraint diff_pair_gap (min 0.12mm) (opt 0.125mm) (max 0.13mm)))
(rule "odd"
  (condition "A.Layer == 'F.Cu'")
  (constraint clearance (min 4mil)))
"""


def test_dru_subset(tmp_path):
    p = tmp_path / "b.kicad_dru"
    p.write_text(DRU)
    rs, ignored = rules.load_dru(str(p))
    assert [r.name for r in rs] == ["neck", "pairs"]
    assert ignored and ignored[0][0] == "odd"
    neck = rs[0]
    assert neck.courtyards == ["U1"] and neck.netclasses == {"DATA"}
    assert rules.dru_value(rs, "/DQS0_P", "PAIR", "diff_pair_gap", which=("opt",)) == 0.125
    assert rules.dru_value(rs, "/D3", "DATA", "diff_pair_gap") is None
    assert rules.dru_value(rs, "/D3", "DATA", "clearance", court="U1", which=("min",)) == 0.1


def test_units():
    assert abs(rules._mm("4mil") - 0.1016) < 1e-9
    assert rules._mm("0.2mm") == 0.2


def test_group_fixed_target_and_match_to_conflict(tmp_path):
    """A group takes either match_to or a fixed target, not both."""
    import os
    import subprocess
    import sys
    import pytest
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    subprocess.run([sys.executable, os.path.join(root, "examples", "gen_demo.py"), str(tmp_path), "--bytes", "1"], check=True)
    base = ('board = "demo.kicad_pcb"\noutput = "o.kicad_pcb"\nlayers = ["F.Cu", "B.Cu"]\n'
            '[class.data]\nnets = [\'^/D\\d+$\']\n[[group]]\nname = "g"\nnets = [\'^/D[0-7]$\']\n')
    from mars.job import Job, JobError
    (tmp_path / "a.toml").write_text(base + 'target = 30.0\ntolerance = 1.0\n')
    j = Job(str(tmp_path / "a.toml"))
    assert j.groups[0].fixed_value == 30.0
    (tmp_path / "b.toml").write_text(base + 'target = 30.0\nmatch_to = "/D0"\n')
    with pytest.raises(JobError):
        Job(str(tmp_path / "b.toml"))
