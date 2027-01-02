"""Pair ends grouped by place, when P and N do not match footprint by footprint."""
from shapely.geometry import Point, box

from mars.board import Pad
from mars.job import _pair_clusters, _pair_ends


def smd(ref, num, net, x, y, w=0.54, h=0.64):
    return Pad(ref, num, net, x, y, 0.0, "roundrect", w, h, ["F.Cu"], 0.0,
               box(x - w / 2, y - h / 2, x + w / 2, y + h / 2), True)


def tht(ref, num, net, x, y, d=1.4):
    return Pad(ref, num, net, x, y, 0.0, "circle", d, d, ["F.Cu", "B.Cu"], 0.9,
               Point(x, y).buffer(d / 2), False)


def test_terminations_and_separated_connector_pins():
    # PHY pins side by side; RJ45 RD+ on pin 3 and RD- on pin 6 (pins 4/5 between);
    # 49.9 ohm terminations as two 0402s next to each other
    P = [smd("U4", "13", "/RX_P", 123.0, 132.4, 0.6, 2.0), tht("J5", "3", "/RX_P", 113.5, 151.85),
         smd("R22", "2", "/RX_P", 116.55, 146.48)]
    N = [smd("U4", "12", "/RX_N", 124.2, 132.4, 0.6, 2.0), tht("J5", "6", "/RX_N", 117.3, 149.3),
         smd("R21", "1", "/RX_N", 117.53, 146.48)]
    others = [tht("J5", "4", "/CT", 114.8, 149.3), tht("J5", "5", "/CTR", 116.0, 151.85)]
    assert _pair_ends(P, N) is None                      # R22 and R21 have one pad each
    ends, taps = _pair_clusters(P, N, 5.0, P + N + others)
    names = sorted((a.ref + "." + a.number, b.ref + "." + b.number) for a, b in ends)
    # the pair ends coupled at the terminations (neighbours), not at the connector
    assert names == [("R22.2", "R21.1"), ("U4.13", "U4.12")]
    tap_names = sorted(q.ref + "." + q.number for t in taps for q in t)
    assert tap_names == ["J5.3", "J5.6"]
    assert _pair_clusters.split == [False, False]


def test_usb_c_duplicate_pins_and_series_resistors():
    # USB-C: B7 D-, A6 D+, A7 D-, B6 D+ along the row; series resistors R3 (D+) and R2 (D-)
    P = [smd("J1", "A6", "/D_P", 155.2, 161.25, 0.3, 1.45), smd("J1", "B6", "/D_P", 156.2, 161.25, 0.3, 1.45),
         smd("R3", "1", "/D_P", 150.79, 153.5)]
    N = [smd("J1", "A7", "/D_N", 155.7, 161.25, 0.3, 1.45), smd("J1", "B7", "/D_N", 154.7, 161.25, 0.3, 1.45),
         smd("R2", "1", "/D_N", 149.75, 153.5)]
    ends, taps = _pair_clusters(P, N, 5.0, P + N)
    j1 = next(e for e in ends if e[0].ref == "J1")
    # D+ on the east at R3/R2, so D+ on the east at J1 too: A6 with B7, not A6 with A7
    assert (j1[0].number, j1[1].number) == ("A6", "B7")
    assert sorted(q.number for t in taps for q in t) == ["A7", "B6"]


def test_short_pair_closes_its_reach():
    # the two ends lie within the default reach of each other: still two ends
    P = [smd("R3", "2", "/U_P", 150.79, 152.48), smd("U2", "1", "/U_P", 147.73, 146.78, 1.65, 0.6)]
    N = [smd("R2", "2", "/U_N", 149.75, 152.48), smd("U2", "2", "/U_N", 147.73, 148.05, 1.65, 0.6)]
    ends, taps = _pair_clusters(P, N, 5.0, P + N)
    assert sorted(a.ref for a, _ in ends) == ["R3", "U2"]
    assert taps == [[], []]
