"""Path geometry: polylines, tangent fillets, offset curves.

A *path* is a list of primitives, each ``("L", a, b)`` or ``("A", a, m, b, c, r, sgn)``
(start, mid, end, centre, radius, +1 for counter-clockwise in KiCad's
y-down screen coordinates measured with atan2 on (x, y)).
"""

import math


def unit(v):
    l = math.hypot(*v)
    return (v[0] / l, v[1] / l) if l > 1e-15 else (0.0, 0.0)


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def add(a, b, k=1.0):
    return (a[0] + b[0] * k, a[1] + b[1] * k)


def left(u):
    """Normal to the left of direction u (in the x-right, y-down plane: rotate by -90 deg)."""
    return (u[1], -u[0])


def merge_collinear(pts):
    """Drop interior points that lie on a straight line between their neighbours."""
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = out[-1], pts[i], pts[i + 1]
        u, v = sub(b, a), sub(c, b)
        cr = u[0] * v[1] - u[1] * v[0]
        if abs(cr) < 1e-9 and u[0] * v[0] + u[1] * v[1] > 0:
            continue
        if math.dist(a, b) < 1e-9:
            continue
        out.append(b)
    out.append(pts[-1])
    return out


def corner(a, v, b):
    """Turn data at vertex v between legs v->a and v->b, or None if (nearly) straight."""
    d1, d2 = sub(a, v), sub(b, v)
    l1, l2 = math.hypot(*d1), math.hypot(*d2)
    if l1 < 1e-9 or l2 < 1e-9:
        return None
    u1, u2 = (d1[0] / l1, d1[1] / l1), (d2[0] / l2, d2[1] / l2)
    inner = math.acos(max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1])))
    turn = math.pi - inner
    if turn < math.radians(0.5):
        return None
    return dict(v=v, u1=u1, u2=u2, l1=l1, l2=l2, inner=inner, turn=turn)


def fillet(c, r):
    """Tangent arc of radius r at corner c: (T1, M, T2, centre, sweep sign)."""
    v, u1, u2 = c["v"], c["u1"], c["u2"]
    tl = r * math.tan(c["turn"] / 2)
    T1, T2 = add(v, u1, tl), add(v, u2, tl)
    bis = unit((u1[0] + u2[0], u1[1] + u2[1]))
    C = add(v, bis, r / math.sin(c["inner"] / 2))
    M = add(C, bis, -r)
    a1 = math.atan2(T1[1] - C[1], T1[0] - C[0])
    a2 = math.atan2(T2[1] - C[1], T2[0] - C[0])
    da = (a2 - a1 + math.pi) % (2 * math.pi) - math.pi
    return T1, M, T2, C, (1 if da > 0 else -1)


def fillet_tl(c, r):
    return r * math.tan(c["turn"] / 2)


def arc_pts(C, r, a0, a1, sgn, n=None):
    da = (a1 - a0) % (2 * math.pi) if sgn > 0 else -((a0 - a1) % (2 * math.pi))
    if n is None:
        n = max(6, int(abs(da) / (math.pi / 48)) + 1)
    return [(C[0] + r * math.cos(a0 + da * k / n), C[1] + r * math.sin(a0 + da * k / n)) for k in range(n + 1)]


def prim_pts(p):
    if p[0] == "L":
        return [p[1], p[2]]
    _, a, m, b, C, r, sgn = p
    return arc_pts(C, r, math.atan2(a[1] - C[1], a[0] - C[0]), math.atan2(b[1] - C[1], b[0] - C[0]), sgn)


def prim_len(p):
    if p[0] == "L":
        return math.dist(p[1], p[2])
    _, a, m, b, C, r, sgn = p
    a0 = math.atan2(a[1] - C[1], a[0] - C[0])
    a1 = math.atan2(b[1] - C[1], b[0] - C[0])
    da = (a1 - a0) % (2 * math.pi) if sgn > 0 else (a0 - a1) % (2 * math.pi)
    return r * da


def tangent(p, at_end):
    """Unit travel direction of a primitive at its start or end."""
    if p[0] == "L":
        return unit(sub(p[2], p[1]))
    _, a, m, b, C, r, sgn = p
    q = b if at_end else a
    rad = unit(sub(q, C))
    # d/dtheta (cos, sin) = (-sin, cos); travel sign follows sgn
    return (-rad[1] * sgn, rad[0] * sgn)


def offset_prim(p, d, nrm_sign=1):
    """Offset a primitive by d along its left normal."""
    if p[0] == "L":
        u = unit(sub(p[2], p[1]))
        n = left(u)
        return ("L", add(p[1], n, d), add(p[2], n, d))
    _, a, m, b, C, r, sgn = p
    out = []
    for q in (a, m, b):
        t = (-(q[1] - C[1]) / r * sgn, (q[0] - C[0]) / r * sgn)
        n = left(t)
        out.append(add(q, n, d))
    r2 = math.dist(out[0], C)
    return ("A", out[0], out[1], out[2], C, r2, sgn)


def path_len(prims):
    return sum(prim_len(p) for p in prims)


def round_polyline(pts, radius_for, rmin_floor=0.005, end_keep=(0.0, 0.0)):
    """Fillet every corner of a polyline.

    ``radius_for(i, corner, rmax_geom)`` returns the radius to use at vertex i
    (it may shrink it for clearance) or None to keep the corner. Each leg is
    shared between its two corners. Returns a primitive list.
    """
    pts = merge_collinear(pts)
    n = len(pts)
    cs = [None] * n
    for i in range(1, n - 1):
        cs[i] = corner(pts[i - 1], pts[i], pts[i + 1])
    tls = [0.0] * n
    rs = [0.0] * n
    fil = [None] * n
    for i in range(1, n - 1):
        c = cs[i]
        if c is None:
            continue
        # leg budgets: half a leg if the neighbouring vertex is also a corner
        b1 = c["l1"] * 0.5 if cs[i - 1] is not None else (c["l1"] * 0.999 if i - 1 > 0 else c["l1"] - end_keep[0])
        b2 = c["l2"] * 0.5 if (i + 1 < n and cs[i + 1] is not None) else (c["l2"] * 0.999 if i + 1 < n - 1 else c["l2"] - end_keep[1])
        # a neighbour already rounded may have used more than half the shared leg
        b1 = min(b1, c["l1"] - tls[i - 1])
        if min(b1, b2) <= 0:
            continue
        rgeo = min(b1, b2) / math.tan(c["turn"] / 2)
        r = radius_for(i, c, rgeo)
        if r is None or r < rmin_floor:
            continue
        rs[i] = r
        tls[i] = fillet_tl(c, r)
        fil[i] = fillet(c, r)
    prims = []
    cur = pts[0]
    for i in range(1, n):
        if i < n - 1 and fil[i] is not None:
            T1, M, T2, C, sgn = fil[i]
            if math.dist(cur, T1) > 1e-7:
                prims.append(("L", cur, T1))
            prims.append(("A", T1, M, T2, C, rs[i], sgn))
            cur = T2
        else:
            if math.dist(cur, pts[i]) > 1e-7:
                prims.append(("L", cur, pts[i]))
            cur = pts[i]
    return prims
