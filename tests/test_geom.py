import math

from mars import geom as G


def test_fillet_is_tangent_and_radius_correct():
    c = G.corner((0, 0), (10, 0), (10, 10))
    T1, M, T2, C, sgn = G.fillet(c, 2.0)
    assert math.dist(T1, C) - 2 < 1e-9 and math.dist(T2, C) - 2 < 1e-9 and math.dist(M, C) - 2 < 1e-9
    assert abs(T1[1]) < 1e-9 and abs(T2[0] - 10) < 1e-9          # tangent points on the legs


def test_round_polyline_shortens_by_the_fillet_loss():
    pts = [(0, 0), (10, 0), (10, 10)]
    prims = G.round_polyline(pts, lambda i, c, rgeo: 2.0)
    L = G.path_len(prims)
    assert abs(L - (20 - (4 - math.pi))) < 1e-6                 # 90 deg: loss (2 - pi/2) r
    assert [p[0] for p in prims] == ["L", "A", "L"]


def test_offset_arcs_are_concentric():
    prims = G.round_polyline([(0, 0), (10, 0), (10, 10)], lambda i, c, rgeo: 2.0)
    arc = [p for p in prims if p[0] == "A"][0]
    a, b = G.offset_prim(arc, 0.1), G.offset_prim(arc, -0.1)
    assert a[4] == b[4] == arc[4]
    assert abs(abs(a[5] - b[5]) - 0.2) < 1e-9


def test_diagonal_nudge_moves_sideways_along_its_neighbours():
    """A diagonal is moved sideways by a few microns with its ends sliding along the segments
    next to it: it stays at 45 degrees, its neighbours keep their directions."""
    from mars.emit import Emitter, _key, _vertices
    pts = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.5, 0.5), (3.0, 1.0), (3.0, 2.0)]
    v = _vertices(pts)
    assert v == [(0.0, 0.0), (2.0, 0.0), (3.0, 1.0), (3.0, 2.0)]

    class E:
        nudges = {}
    d = 0.003
    sh = (d / math.sqrt(2), -d / math.sqrt(2))          # to the lower right, across the diagonal
    E.nudges[(7, "F.Cu", _key(v[1]), _key(v[2]))] = sh
    out = Emitter.nudged(E, 7, "F.Cu", v)
    a, b = out[1], out[2]
    assert abs(a[1]) < 1e-9 and abs(b[0] - 3.0) < 1e-9            # still on the two neighbours' lines
    assert abs((b[0] - a[0]) - (b[1] - a[1])) < 1e-9              # still a diagonal
    dist = ((a[0] - 2.0) * 1 + (a[1] - 0.0) * -1) / math.sqrt(2)  # sideways move
    assert abs(dist - d) < 1e-9
    assert Emitter.nudged(E, 8, "F.Cu", v) == v                   # another object: untouched
