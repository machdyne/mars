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
