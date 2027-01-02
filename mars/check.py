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
import re

import shapely
from shapely.geometry import LineString, Point
from shapely.strtree import STRtree

from .board import Board, arc_sweep
from .job import _aslist


class Report:
    def __init__(self):
        self.items = collections.defaultdict(list)
        self.stats = {}

    def add(self, kind, msg):
        self.items[kind].append(msg)

    @property
    def ok(self):
        return not any(self.items[k] for k in ("unconnected", "clearance", "spacing", "width", "corner", "length",
                                               "skew", "crosstalk", "plane split", "return path"))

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

    # ---- nets with more pads than the object connects (a termination beyond the far pad):
    # lengths, skew, coupling and the pair width rule are taken on the way between the object's
    # own pads, not on the branch
    onpath = {}                             # net -> (set of track ids, list of vias) on that way
    padcount = collections.Counter(p.net for p in b.pads)
    for r in job.rnets:
        for k, n in enumerate(r.nets):
            pads = [e[k] for e in r.pads] if r.is_pair else list(r.pads)
            if len(pads) == 2 and padcount[n] > 2:
                way = _way_between(b, n, pads[0], pads[1])
                if way is not None:
                    onpath[n] = way

    for r in job.rnets:                     # a pair is measured the same way on both nets
        if r.is_pair and (r.nets[0] in onpath) != (r.nets[1] in onpath):
            onpath.pop(r.nets[0], None)
            onpath.pop(r.nets[1], None)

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
    excl = [re.compile(x) for x in _aslist(job.raw.get("exclude_refs", []))] if job.raw.get("exclude_open") else []
    for p in b.pads:
        if p.net in cls_of and not any(e.search(p.ref) for e in excl):
            padsets[p.net].add("%s.%s" % (p.ref, p.number))    # pads this job leaves to a later one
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
            if k == "track" and not (n in onpath and id(ref) not in onpath[n][0]):
                w, c = rule(cls, ref.geom())
                lo = min(w, cls.layer_width.get(ly, w))      # another impedance width on this layer
                if ref.width < lo - 1e-4 or ref.width > max(cls.width, w) + 1e-4:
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
                if job.via_track_clearance and {k, k2} == {"via", "track"}:
                    need = max(need, job.via_track_clearance)
                if job.via_clearance and k == "via" and k2 == "via":
                    need = max(need, job.via_clearance)
                if pair_of.get(n) == n2:
                    need = min(cls.gap - 0.005, need)
                elif n2 in cls_of and job.spacing_mode != "soft" and \
                        not any(z.intersects(g) or z.intersects(g2) for z in zones.values()):
                    sp = job.spacing(cls, cls_of[n2])
                    if sp > need and d < sp - 1e-3:
                        pt = shapely.ops.nearest_points(g, g2)[0]
                        rep.add("spacing", "%s / %s on %s: %.3f mm < %.3f (spacing rule) at (%.2f, %.2f)"
                                % (n, n2, ly, d, sp, pt.x, pt.y))
                        continue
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

    # ---- hole to hole: a drilled via against every other hole, of any net (the drill
    # cannot tell nets apart; two vias of one net piled on each other are a fault too)
    h2h = job.hole_clearance
    seen_pairs = set()
    for i, v in enumerate(b.vias):
        if v.net not in cls_of:
            continue
        g = Point(v.x, v.y).buffer(v.drill / 2, 32)
        for j in htree.query(g.buffer(h2h)):
            if j == i or (min(i, j), max(i, j)) in seen_pairs:
                continue
            hg, hn = holes[j]
            d = g.distance(hg)
            if d < h2h - 1e-3:
                seen_pairs.add((min(i, j), max(i, j)))
                rep.add("clearance", "%s via at (%.2f, %.2f): %.3f mm hole to hole (%s), rule %.3f"
                        % (v.net, v.x, v.y, d, hn or "no net", h2h))

    # ---- corners: straight segments meeting at an angle (no via/pad there)
    vpts = collections.defaultdict(set)
    for v in b.vias:
        vpts[v.net].add((round(v.x, 3), round(v.y, 3)))
    pads_of_net = collections.defaultdict(list)
    for p in b.pads:
        pads_of_net[p.net].append(p)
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
        # two tracks meeting on a pad of their net are two branches leaving the pad, not a corner
        if any(p.net == n and ly in p.layers and p.geom.buffer(1e-4).contains(Point(x, y)) for p in pads_of_net[n]):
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
        if t.net in onpath and id(t) not in onpath[t.net][0]:
            continue
        L[t.net] += t.length()
    si = None
    if any(g.unit == "ps" for g in job.groups) or "si" in job.raw:
        from .si import SI
        si = SI(job, b)
        TT, VV = collections.defaultdict(list), collections.defaultdict(list)
        for t in b.tracks:
            if t.net in onpath and id(t) not in onpath[t.net][0]:
                continue
            TT[t.net].append(t)
        for v in b.vias:
            if v.net in onpath and id(v) not in onpath[v.net][1]:
                continue
            VV[v.net].append(v)

    def rdelay(r):
        ds = []
        for k, n in enumerate(r.nets):
            pads = [e[k] for e in r.pads] if r.is_pair else r.pads
            ds.append(si.net_delay(n, TT[n], VV[n], pads))
        return sum(ds) / len(ds)

    def rlen(r):
        return sum(L[n] for n in r.nets) / len(r.nets)
    byid = {r.id: r for r in job.rnets}
    for gr in job.groups:
        f = rdelay if gr.unit == "ps" else rlen
        lens = {m: f(byid[m]) for m in gr.members}
        if gr.fixed_value is not None:
            tgt = gr.fixed_value + gr.offset
        elif gr.fixed_ref:
            fr = []
            for n in gr.fixed_ref:
                ts, vs = TT[n] if si else None, VV[n] if si else None
                way = _ref_way(b, n, gr.between) if gr.between else None
                if way is not None:      # a reference with a branch: the way between the two named parts
                    ts = [t for t in b.tracks if t.net == n and id(t) in way[0]]
                    vs = [v for v in b.vias if v.net == n and id(v) in way[1]]
                elif ts is None:
                    ts = [t for t in b.tracks if t.net == n and (n not in onpath or id(t) in onpath[n][0])]
                if gr.unit == "ps":
                    fr.append(si.net_delay(n, ts, vs, [p for p in b.pads if p.net == n]))
                else:
                    fr.append(sum(t.length() for t in ts))
            tgt = sum(fr) / len(fr) + gr.offset
        elif gr.trim:
            from .route import trim_target
            tgt = trim_target(lens.values(), gr.tolerance) + gr.offset
        else:
            tgt = lens[gr.ref] + gr.offset if gr.ref >= 0 else max(lens.values())
        worst = 0.0
        for m, l in lens.items():
            if m == gr.ref:
                continue
            worst = max(worst, abs(l - tgt))
            if abs(l - tgt) > gr.tolerance + 1e-6:
                rep.add("length", "%s in %s: %.2f %s, target %.2f +/- %.2f" % (byid[m].name, gr.name, l, gr.unit, tgt, gr.tolerance))
        others = [l for m, l in lens.items() if m != gr.ref] or [tgt]
        rep.stats["group " + gr.name] = "target %.2f %s, worst offset %.2f %s, members %.2f to %.2f" % (
            tgt, gr.unit, worst, gr.unit, min(others), max(others))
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
        tp = [t for t in b.tracks if t.net == P and (P not in onpath or id(t) in onpath[P][0])]
        tn = [t for t in b.tracks if t.net == N and (N not in onpath or id(t) in onpath[N][0])]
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
    if si is not None and "si" in job.raw:
        si_checks(job, b, si, rep, cls_of, pair_of)
    rep.stats["tracks"] = "%d segments/arcs, %d arcs, %d vias on routed nets" % (
        sum(1 for t in b.tracks if t.net in cls_of), sum(1 for t in b.tracks if t.net in cls_of and t.is_arc),
        sum(1 for v in b.vias if v.net in cls_of))
    return rep


def _ref_way(b, net, between):
    """Way of ``net`` between its pads on the two footprints named in ``between`` (regexes)."""
    import re
    ends = []
    for rx in between:
        ps = [p for p in b.pads if p.net == net and re.search(rx, p.ref)]
        if len(ps) != 1:
            return None
        ends.append(ps[0])
    return _way_between(b, net, ends[0], ends[1])


def _way_between(b, net, pa, pb):
    """Tracks and vias of ``net`` on the shortest copper way between two of its pads:
    (set of track ids, set of via ids), or None if the pads are not connected."""
    import heapq
    key = lambda x, y: (round(x, 3), round(y, 3))
    adj = collections.defaultdict(list)             # (x, y, layer) -> [(node, length, track or via)]
    ends = []
    for t in b.tracks:
        if t.net != net:
            continue
        g = t.geom()
        (x0, y0), (x1, y1) = g.coords[0], g.coords[-1]
        a, c = key(x0, y0) + (t.layer,), key(x1, y1) + (t.layer,)
        adj[a].append((c, t.length(), t)); adj[c].append((a, t.length(), t))
        ends += [(x0, y0, a), (x1, y1, c)]
    # an end that meets nothing exactly: it may sit on another track of the net (a T junction, or a
    # joint that is off by a few microns but overlaps). The other track is then split at that point.
    own = [t for t in b.tracks if t.net == net]
    vias_at = {key(v.x, v.y) for v in b.vias if v.net == net}
    count = collections.Counter(n for _, _, n in ends)
    wmin = min([t.width for t in own] or [0.0])
    loose = [(x, y, n, None) for x, y, n in ends if count[n] == 1 and n[:2] not in vias_at]
    # a via in the middle of a track joins it there as well
    loose += [(v.x, v.y, key(v.x, v.y) + (ly,), 1e-3) for v in b.vias if v.net == net for ly in {t.layer for t in own}]
    for x, y, n, reach in loose:
        pt = Point(x, y)
        for t in own:
            if t.layer != n[2]:
                continue
            g = t.geom()
            (x0, y0), (x1, y1) = g.coords[0], g.coords[-1]
            a, c = key(x0, y0) + (t.layer,), key(x1, y1) + (t.layer,)
            # copper overlaps when the end is closer to the other centreline than the two half widths
            if n in (a, c) or g.distance(pt) > (reach or 0.9 * (t.width + wmin) / 2):
                continue
            s_ = g.project(pt) / max(g.length, 1e-12) * t.length()
            adj[n].append((a, s_, t)); adj[a].append((n, s_, t))
            adj[n].append((c, t.length() - s_, t)); adj[c].append((n, t.length() - s_, t))
    for v in b.vias:
        if v.net != net:
            continue
        here = [n for n in list(adj) if n[:2] == key(v.x, v.y)]
        for i in here:
            for k in here:
                if i != k:
                    adj[i].append((k, 0.0, v))
    inpad = lambda p: {key(v.x, v.y) for v in b.vias if v.net == net and p.geom.distance(Point(v.x, v.y)) < 1e-3}

    def at(p):
        vp = inpad(p)                                # a via in the pad: the way may leave on any layer
        return [n for x, y, n in ends if (n[2] in p.layers and p.geom.distance(Point(x, y)) < 1e-3) or n[:2] in vp]
    src, dst = at(pa), set(at(pb))
    if not src or not dst:
        return None
    dist, prev, heap = {}, {}, []
    for n in src:
        dist[n] = 0.0; heapq.heappush(heap, (0.0, id(n), n))
    hit = None
    while heap:
        d, _, n = heapq.heappop(heap)
        if d > dist.get(n, 1e30):
            continue
        if n in dst:
            hit = n; break
        for m, l, obj in adj[n]:
            if d + l < dist.get(m, 1e30):
                dist[m] = d + l; prev[m] = (n, obj); heapq.heappush(heap, (d + l, id(m), m))
    if hit is None:
        return None
    ts, vs = set(), set()
    n = hit
    while n in prev:
        n, obj = prev[n]
        (ts if hasattr(obj, "width") else vs).add(id(obj))
    # a way that leaves a pad on another layer goes through the via in that pad
    for p, node in ((pb, hit), (pa, n)):
        if node[2] not in p.layers:
            vs |= {id(v) for v in b.vias if v.net == net and key(v.x, v.y) == node[:2]}
    return ts, vs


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


def si_checks(job, b, si, rep, cls_of, pair_of):
    """Crosstalk and return-path checks ([si] in the job)."""
    victims = set(cls_of)
    group_of = {}
    byid = {r.id: r for r in job.rnets}
    for gr in job.groups:
        for m in gr.members:
            for n in byid[m].nets:
                group_of.setdefault(n, set()).add(gr.name)
    # [si] same_driver: sets of nets that are always driven from the same end (an address and
    # control bus from its controller), whatever length groups they are in
    for k, pats in enumerate(si.cfg.get("same_driver", [])):
        pats = [pats] if isinstance(pats, str) else pats
        for n in victims:
            if any(re.search(p_, n) for p_ in pats):
                group_of.setdefault(n, set()).add("same_driver %d" % k)
    xt = si.crosstalk(victims, group_of, partner=pair_of)
    worst = max(xt.items(), key=lambda kv: kv[1]["total"]) if xt else None
    for v, r in sorted(xt.items(), key=lambda kv: -kv[1]["total"]):
        if r["total"] > si.xmax:
            rep.add("crosstalk", "%s: %.1f %% (FEXT %.1f, NEXT %.1f), worst from %s" % (
                v, 100 * r["total"], 100 * r["fext"], 100 * r["next"], r["worst"][0][0]))
    if worst:
        rep.stats["crosstalk"] = "worst %s %.1f %% (budget %.0f %%, rise time %.0f ps)" % (
            worst[0], 100 * worst[1]["total"], 100 * si.xmax, si.tr)
    cov, bad = si.return_paths(victims)
    if cov is None:
        rep.add("note", "zones are not filled in this file: return paths not checked (fill zones and save first)")
        return
    courts = [fp.courtyard for fp in b.footprints if fp.courtyard is not None and len(fp.pads) > 16]
    for kind, net, ly, ref, nets, L, x, y in cov["details"]:
        if kind == "split":
            rep.add("plane split", "%s on %s crosses %s on %s (%.1f mm) at (%.1f, %.1f)" % (net, ly, nets, ref, L, x, y))
        elif not any(c.buffer(1.0).contains(shapely.Point(x, y)) for c in courts):
            rep.add("plane void", "%s on %s: %.1f mm over a void in %s at (%.1f, %.1f)" % (net, ly, L, ref, x, y))
    for net, x, y, lc, need, *_ in bad:
        rep.add("return path", "%s via at (%.2f, %.2f) %s: needs %s" % (net, x, y, lc, need))
    rep.stats["return paths"] = "%.1f mm over voids, %.1f mm across splits, %d layer changes without a return path" % (
        sum(cov["uncovered"].values()), sum(cov["splits"].values()), len(bad))
