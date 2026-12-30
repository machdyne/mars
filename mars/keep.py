"""Keep existing copper of routed nets inside chosen regions (``keep = [...]`` in the job).

Typical use: keep a proven BGA fan-out and connector breakout, and route only the
part in between. Tracks of single-ended routed nets that lie inside a keep region
stay on the board; a straight track that crosses the region's edge is cut there.
Each kept piece that ends inside the region without reaching anything else (a
"cut end") becomes the routing terminal for the pad it hangs off, so the router
continues from where the kept escape stops. Pairs are not kept (they are routed
whole).
"""

import math

from shapely.geometry import LineString, Point
from shapely.ops import unary_union

from .board import Track, Via

EPS = 2e-3


def _close(a, b):
    return math.dist(a, b) < EPS


def _out_dir(t, pt):
    """Unit direction in which track t leaves its end pt (tangent for arcs)."""
    if t.mid is None:
        o = t.b if math.dist(pt, t.a) < EPS else t.a
        d = (pt[0] - o[0], pt[1] - o[1])
    else:
        from .board import arc_centre
        c = arc_centre(t.a, t.mid, t.b)
        r = (pt[0] - c[0], pt[1] - c[1])
        d = (-r[1], r[0])
        # orient away from the arc's middle
        m = (t.mid[0] - pt[0], t.mid[1] - pt[1])
        if d[0] * m[0] + d[1] * m[1] > 0:
            d = (-d[0], -d[1])
    n = math.hypot(*d) or 1.0
    return (d[0] / n, d[1] / n)


def compute(job):
    """Fill job.kept {net: (tracks, vias)} and job.cuts {net: [(layer, x, y, pad), ...]}."""
    job.kept, job.cuts, job.cut_dir = {}, {}, {}
    specs = job.raw.get("keep", [])
    if not specs:
        return
    regs = []
    for s in specs:
        if isinstance(s, str):
            regs.append(job.zones[job.zone(s) - 1].geom)
        else:
            regs.append(job._region(s))
    region = unary_union(regs)
    singles = {r.nets[0]: r for r in job.rnets if not r.is_pair}
    b = job.board
    for net, r in singles.items():
        ts, vs = [], []
        for t in b.tracks:
            if t.net != net or t.length() < 0.01:      # (near) zero-length pieces would hide a free end
                continue
            g = t.geom()
            if region.covers(g):
                ts.append(t)
            elif t.mid is None and g.intersects(region):
                inter = g.intersection(region)
                parts = [inter] if inter.geom_type == "LineString" else [q for q in getattr(inter, "geoms", []) if q.geom_type == "LineString"]
                for q in parts:
                    c = list(q.coords)
                    if len(c) >= 2 and math.dist(c[0], c[-1]) > 0.01:
                        # keep the original endpoint exactly where it is
                        a = t.a if _close(c[0], t.a) else (t.b if _close(c[0], t.b) else tuple(c[0]))
                        e = t.a if _close(c[-1], t.a) else (t.b if _close(c[-1], t.b) else tuple(c[-1]))
                        ts.append(Track(net, t.layer, t.width, a, e))
        for v in b.vias:
            if v.net == net and region.covers(Point(v.x, v.y)):
                vs.append(v)
        if not ts and not vs:
            continue
        pads = r.pads
        # connectivity: union-find over kept items and pads
        items = [("t", t) for t in ts] + [("v", v) for v in vs] + [("p", p) for p in pads]
        par = list(range(len(items)))

        def find(i):
            while par[i] != i:
                par[i] = par[par[i]]
                i = par[i]
            return i

        def union(i, j):
            par[find(i)] = find(j)

        def ends(it):
            k, o = it
            if k == "t":
                return [(o.layer, o.a), (o.layer, o.b)]
            if k == "v":
                return [(None, (o.x, o.y))]
            return []

        def touches(it, layer, pt):
            k, o = it
            if k == "t":
                return o.layer == layer and o.geom().distance(Point(pt)) < EPS
            if k == "v":
                return math.dist((o.x, o.y), pt) < 0.01     # tracks end on a via's centre
            return (layer is None or layer in o.layers) and o.geom.distance(Point(pt)) < EPS
        # an end that lands on another item connects to it
        deg = {}
        for i, it in enumerate(items):
            for (ly, pt) in ends(it):
                n = 0
                for j, jt in enumerate(items):
                    if j != i and touches(jt, ly, pt):
                        union(i, j)
                        n += 1
                deg[(i, pt)] = n
        cuts = []
        for i, it in enumerate(items):
            if it[0] != "t":
                continue
            for (ly, pt) in ends(it):
                if deg[(i, pt)]:
                    continue
                # a free end: which pad does this piece hang off?
                root = find(i)
                pad = next((p for k, (kk, p) in enumerate(items) if kk == "p" and find(k) == root), None)
                if pad is not None:
                    cuts.append((ly, pt[0], pt[1], pad))
                    job.cut_dir[(net, ly, round(pt[0], 6), round(pt[1], 6))] = _out_dir(it[1], pt)
        # a kept via whose other layers lost their tracks is a free end too (any layer may leave it)
        for i, it in enumerate(items):
            if it[0] != "v":
                continue
            o = it[1]
            lys = {jt[1].layer for jt in items if jt[0] == "t" and jt[1].geom().distance(Point(o.x, o.y)) < o.size / 2}
            # layers where the old route left this via, but whose tracks were not kept
            gone = {t.layer for t in b.tracks if t.net == net and t.length() >= 0.01
                    and t.geom().distance(Point(o.x, o.y)) < o.size / 2} - lys
            if gone and len(lys) <= 1:
                root = find(i)
                pad = next((p for k, (kk, p) in enumerate(items) if kk == "p" and find(k) == root), None)
                if pad is not None:
                    cuts.append((None, o.x, o.y, pad))
        # keep only components that reach a pad (others are left-overs of the old route)
        keep_ids = {find(k) for k, (kk, _) in enumerate(items) if kk == "p"}
        kt = [o for k, (kk, o) in enumerate(items) if kk == "t" and find(k) in keep_ids]
        kv = [o for k, (kk, o) in enumerate(items) if kk == "v" and find(k) in keep_ids]
        if kt or kv:
            job.kept[net] = (kt, kv)
        if cuts:
            job.cuts[net] = cuts
