from mars.si import parallel, read_pin_delays
from mars.board import Track


def test_pin_delays_vivado_and_plain(tmp_path):
    v = tmp_path / "viv.csv"
    v.write_text("Pin Number,Site,Min Trace Delay (ps),Max Trace Delay (ps)\nA1,IOB_X0Y1,100,110\nB2,IOB,90.5,91.5\n")
    assert read_pin_delays(str(v)) == {"A1": 105.0, "B2": 91.0}
    p = tmp_path / "plain.csv"
    p.write_text("# pin, ps\nA1, 12.5\nB2,7\n")
    assert read_pin_delays(str(p)) == {"A1": 12.5, "B2": 7.0}


def test_parallel_overlap_and_gap():
    a = Track("a", "F.Cu", 0.15, (0, 0), (10, 0))
    b = Track("b", "F.Cu", 0.15, (4, 0.5), (20, 0.5))
    L, g = parallel(a, b)
    assert abs(L - 6) < 1e-9 and abs(g - 0.35) < 1e-9
    c = Track("c", "F.Cu", 0.15, (0, 1), (10, 3))
    assert parallel(a, c)[0] == 0
