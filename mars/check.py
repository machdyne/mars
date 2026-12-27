"""Independent checks of a routed board against a job.

These do not reuse the router's grid: they work on the board's real copper
(segments, arcs, vias, pads) with shapely.

* connectivity: every routed net joins all its pads;
* clearance: routed copper against all other copper and the board edge,
  with the job's class/zone rules (pairs: P to N at least the gap);
* widths: track widths as the rules say;
* corners: no two straight segments of a net meet at an angle (arcs only);
* lengths: length groups within tolerance, pair P/N skew;
* coupling: how much of each pair is not running at its gap.

KiCad's own DRC stays the final referee; run it as well.
"""

import collections
import math

import shapely
from shapely.geometry import LineString, Point
from shapely.strtree import STRtree

from .board import Board, arc_sweep


class Report:
    def __init__(self):
        self.items = collections.defaultdict(list)
        self.stats = {}

    def add(self, kind, msg):
        self.items[kind].append(msg)

    @property
    def ok(self):
        return not any(self.items[k] for k in ("unconnected", "clearance", "width", "corner", "length", "skew"))

    def text(self):
        out = ["mars check: %s" % ("PASS" if self.ok else "FAIL")]
        for k, v in self.stats.items():
            out.append("  %s: %s" % (k, v))
        for k, lst in self.items.items():
            if not lst:
                continue
            out.append("%s: %d" % (k, len(lst)))
            for m in lst[:25]:
                out.append("  " + m)
            if len(lst) > 25:
                out.append("  ... %d more" % (len(lst) - 25))
        return "\n".join(out)


def check(job, board_path, skew_max=1.0):
    b = Board(board_path)
    rep = Report()
    cls_of, pair_of = {}, {}
    for r in job.rnets:
        for n in r.nets:
            cls_of[n] = r.cls
        if r.is_pair:
            pair_of[r.nets[0]] = r.nets[1]
            pair_of[r.nets[1]] = r.nets[0]
    zones = {zi: z.geom for zi, z in enumerate(job.zones, start=1)}

    def rule(cls, g):
        w, c = cls.width, cls.clearance
        for zi, (zw, zc) in cls.zones.items():
            if zones[zi].intersects(g):
                w, c = min(w, zw), min(c, zc)
        return w, c

    # ---- copper objects per layer
    objs = collections.defaultdict(list)   # layer -> [(geom, net, kind, ref)]
    for p in b.pads:
        for ly in p.layers:
            objs[ly].append((p.geom, p.net, "pad", "%s.%s" % (p.ref, p.number)))
    for t in b.tracks:
        objs[t.layer].append((t.geom().buffer(t.width / 2, 16), t.net, "track", t))
    for v in b.vias:
        g = Point(v.x, v.y).buffer(v.size / 2, 32)
        for ly in b.copper:
            objs[ly].append((g, v.net, "via", v))
    holes = [(Point(v.x, v.y).buffer(v.drill / 2, 32), v.net) for v in b.vias] + \
            [(Point(p.x, p.y).buffer(p.drill / 2, 32), p.net or None) for p in b.pads if p.drill > 0]
    htree = STRtree([h[0] for h in holes])

    # ---- connectivity (union-find over touching copper of the same net)
    parent = {}

    def find(a):
        while parent.setdefault(a, a) != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for ly, lst in objs.items():
        bynet = collections.defaultdict(list)
        for i, (g, n, k, ref) in enumerate(lst):
            if n in cls_of:
                bynet[n].append((g, k, ref))
        for n, items in bynet.items():
            geoms = [x[0] for x in items]
            tree = STRtree(geoms)
            for i, g in enumerate(geoms):
                for j in tree.query(g.buffer(1e-4)):
                    if j > i and geoms[j].distance(g) < 1e-4:
                        a, c = items[i][2], items[j][2]
                        ka = id(a) if not isinstance(a, str) else a
                        kc = id(c) if not isinstance(c, str) else c
                        parent[find(ka)] = find(kc)
    padsets = collections.defaultdict(set)
    for p in b.pads:
        if p.net in cls_of:
            padsets[p.net].add("%s.%s" % (p.ref, p.number))
    for n, ps in padsets.items():
        roots = {find(x) for x in ps}
        if len(roots) > 1:
            rep.add("unconnected", "%s: pads in %d separate pieces" % (n, len(roots)))

    # ---- clearance and widths
    nclr = 0
    for ly, lst in objs.items():
        geoms = [x[0] for x in lst]
        tree = STRtree(geoms)
        for i, (g, n, k, ref) in enumerate(lst):
            if n not in cls_of or k == "pad":
                continue
            cls = cls_of[n]
            if k == "track":
                w, c = rule(cls, ref.geom())
                if ref.width < w - 1e-4 or ref.width > max(cls.width, w) + 1e-4:
                    rep.add("width", "%s on %s: %.3f mm (rule %.3f)" % (n, ly, ref.width, w))
            for j in tree.query(g.buffer(1.0)):
                g2, n2, k2, ref2 = lst[j]
                if n2 == n and n:
                    continue
                if k2 != "pad" and n2 in cls_of and j < i:
                    continue   # pair checked once
                d = g.distance(g2)
                if d > 0.6:
                    continue
                _, c1 = rule(cls, g)
                need = c1
                if n2 in cls_of:
                    need = max(need, rule(cls_of[n2], g2)[1])
                if pair_of.get(n) == n2:
                    need = min(cls.gap - 0.005, need)
                if d < need - 1e-3:
                    nclr += 1
                    pt = shapely.ops.nearest_points(g, g2)[0]
                    rep.add("clearance", "%s / %s on %s: %.3f mm < %.3f at (%.2f, %.2f)"
                            % (n, n2 or "(no net)", ly, d, need, pt.x, pt.y))
        for (g, n, k, ref) in lst:
            if n not in cls_of or k in ("pad", "via"):
                continue
            for j in htree.query(g.buffer(job.hole_copper)):
                hg, hn = holes[j]
                if hn == n:
                    continue
                d = g.distance(hg)
                if d < job.hole_copper - 1e-3:
                    rep.add("clearance", "%s on %s: %.3f mm from a hole (%s), rule %.3f" % (n, ly, d, hn or "no net", job.hole_copper))
        if b.outline is not None:
            bd = b.outline.boundary
            for (g, n, k, ref) in lst:
                if n in cls_of and k != "pad":
                    d = g.distance(bd)
                    if d < job.edge_clearance - 1e-3 or not b.outline.contains(g.centroid):
                        rep.add("clearance", "%s on %s: %.3f mm from the board edge" % (n, ly, d))

    # ---- corners: straight segments meeting at an angle (no via/pad there)
    vpts = collections.defaultdict(set)
    for v in b.vias:
        vpts[v.net].add((round(v.x, 3), round(v.y, 3)))
    ends = collections.defaultdict(list)
    for t in b.tracks:
        if t.net in cls_of:
            for e, o in ((t.a, t.b), (t.b, t.a)):
                ends[(t.net, t.layer, round(e[0], 4), round(e[1], 4))].append((t, e, o))
    ncorner = 0
    for (n, ly, x, y), lst in ends.items():
        segs = [x_ for x_ in lst if not x_[0].is_arc]
        if len(lst) != 2 or len(segs) != 2:
            continue
        if (round(x, 3), round(y, 3)) in vpts[n]:
            continue
        (t1, e1, o1), (t2, e2, o2) = segs
        u = (e1[0] - o1[0], e1[1] - o1[1])
        v = (o2[0] - e2[0], o2[1] - e2[1])
        lu, lv = math.hypot(*u), math.hypot(*v)
        if lu < 1e-6 or lv < 1e-6:
            continue
        ang = math.degrees(math.acos(max(-1, min(1, (u[0] * v[0] + u[1] * v[1]) / (lu * lv)))))
        if ang > 1.0:
            ncorner += 1
            rep.add("corner", "%s on %s: %.0f deg corner at (%.2f, %.2f)" % (n, ly, ang, x, y))

    # ---- lengths
    L = collections.defaultdict(float)
    for t in b.tracks:
        L[t.net] += t.length()
    def rlen(r):
        return sum(L[n] for n in r.nets) / len(r.nets)
    byid = {r.id: r for r in job.rnets}
    for gr in job.groups:
        lens = {m: rlen(byid[m]) for m in gr.members}
        tgt = lens[gr.ref] + gr.offset if gr.ref >= 0 else max(lens.values())
        worst = 0.0
        for m, l in lens.items():
            if m == gr.ref:
                continue
            worst = max(worst, abs(l - tgt))
            if abs(l - tgt) > gr.tolerance + 1e-6:
                rep.add("length", "%s in %s: %.2f mm, target %.2f +/- %.2f" % (byid[m].name, gr.name, l, tgt, gr.tolerance))
        rep.stats["group " + gr.name] = "target %.2f mm, worst offset %.2f mm" % (tgt, worst)
    worst_skew = 0.0
    for r in job.rnets:
        if r.is_pair:
            s = abs(L[r.nets[0]] - L[r.nets[1]])
            worst_skew = max(worst_skew, s)
            if s > skew_max:
                rep.add("skew", "%s: P/N skew %.3f mm" % (r.name, s))
    if any(r.is_pair for r in job.rnets):
        rep.stats["pair skew"] = "max %.3f mm" % worst_skew

    # ---- coupling
    unc = {}
    for r in job.rnets:
        if not r.is_pair:
            continue
        P, N = r.nets
        tp = [t for t in b.tracks if t.net == P]
        tn = [t for t in b.tracks if t.net == N]
        coupled = 0.0
        pitch = r.cls.pitch
        for a in tp:
            for c in tn:
                if a.layer != c.layer:
                    continue
                coupled += _coupled(a, c, pitch)
        unc[r.name] = L[P] - coupled
    if unc:
        rep.stats["pair uncoupled length"] = ", ".join("%s %.2f mm" % kv for kv in sorted(unc.items()))
    rep.stats["tracks"] = "%d segments/arcs, %d arcs, %d vias on routed nets" % (
        sum(1 for t in b.tracks if t.net in cls_of), sum(1 for t in b.tracks if t.net in cls_of and t.is_arc),
        sum(1 for v in b.vias if v.net in cls_of))
    return rep


def _coupled(a, c, pitch, tol=0.002):
    """Length of track a that runs at centre distance ``pitch`` alongside track c."""
    if not a.is_arc and not c.is_arc:
        u = (a.b[0] - a.a[0], a.b[1] - a.a[1])
        lu = math.hypot(*u)
        v = (c.b[0] - c.a[0], c.b[1] - c.a[1])
        lv = math.hypot(*v)
        if lu < 1e-9 or lv < 1e-9:
            return 0.0
        u = (u[0] / lu, u[1] / lu)
        if abs(abs(u[0] * v[0] / lv + u[1] * v[1] / lv) - 1) > 1e-4:
            return 0.0
        d = abs((c.a[0] - a.a[0]) * u[1] - (c.a[1] - a.a[1]) * u[0])
        if abs(d - pitch) > tol:
            return 0.0
        t0 = (c.a[0] - a.a[0]) * u[0] + (c.a[1] - a.a[1]) * u[1]
        t1 = (c.b[0] - a.a[0]) * u[0] + (c.b[1] - a.a[1]) * u[1]
        lo, hi = max(0, min(t0, t1)), min(lu, max(t0, t1))
        return max(0.0, hi - lo)
    if a.is_arc and c.is_arc:
        sa, sc = arc_sweep(a.a, a.mid, a.b), arc_sweep(c.a, c.mid, c.b)
        if sa is None or sc is None or math.dist(sa[0], sc[0]) > tol or abs(abs(sa[1] - sc[1]) - pitch) > tol:
            return 0.0
        # angular overlap
        def rng(s):
            a0, sw = s[2], s[3]
            return (a0, a0 + sw) if sw > 0 else (a0 + sw, a0)
        ra, rc = rng(sa), rng(sc)
        best = 0.0
        for k in (-2, -1, 0, 1, 2):
            off = k * 2 * math.pi
            lo, hi = max(ra[0], rc[0] + off), min(ra[1], rc[1] + off)
            best = max(best, hi - lo)
        return max(0.0, best) * sa[1]
    return 0.0
