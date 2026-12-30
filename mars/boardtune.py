"""Length / delay tuning on an already routed board (from mars or any other router).

    python3 -m mars tune JOB BOARD -o OUT

For each length group of the job, the objects below their window get
accordion meanders inserted into one of their straight segments:

* single nets: an accordion of the net's own width;
* pairs: the accordion is built on the pair's centreline, filleted, then
  offset to P and N, so the pair stays coupled with concentric arcs.

Every corner of a meander is a tangent arc, and the legs keep the class's
``meander_gap``. Clearance to all other copper (plus the job's spacing rules)
is checked with shapely before a meander is accepted.

If a member is longer than its window allows, the group's reference (a pair
or net that the job routes) is lengthened so that the whole group fits; it
moves by at most ``max_ref_shift``. Nothing is ever shortened.
"""

import collections
import math

from shapely.geometry import LineString, Point

from . import geom as G
from .board import Board, Track
from .emit import CuIndex


class Tuner:
    def __init__(self, job, board, si=None, log=print):
        self.job, self.b, self.log = job, board, log
        from .si import SI
        self.si = si or SI(job, board)
        self.cls_of = {n: r.cls for r in job.rnets for n in r.nets}
        self.rn_of = {n: r for r in job.rnets for n in r.nets}
        self.zone_geoms = [z.geom for z in job.zones]
        self.ix = CuIndex()
        self.track_ids = {}
        for i, t in enumerate(board.tracks):
            self._add_track(t)
        for p in board.pads:
            for ly in p.layers:
                self.ix.add(ly, p.geom, ("net", p.net), 0.0, "pad")
        for v in board.vias:
            g = Point(v.x, v.y).buffer(v.size / 2, 16)
            for ly in board.copper:
                self.ix.add(ly, g, ("net", v.net), 0.0, "via")
        if board.outline is not None:
            for ly in board.copper:
                self.ix.add(ly, board.outline.boundary, ("edge",), job.edge_clearance, "edge")

    def _add_track(self, t):
        self.ix.add(t.layer, t.geom().buffer(t.width / 2, 8), ("net", t.net), 0.0, ("track", id(t)))

    # ---------------------------------------------------------------- metrics
    def delay(self, r):
        ds = []
        for k, n in enumerate(r.nets):
            ts = [t for t in self.b.tracks if t.net == n]
            vs = [v for v in self.b.vias if v.net == n]
            pads = [e[k] for e in r.pads] if r.is_pair else r.pads
            ds.append(self.si.net_delay(n, ts, vs, pads))
        return sum(ds) / len(ds)

    def length(self, r):
        return sum(sum(t.length() for t in self.b.tracks if t.net == n) for n in r.nets) / len(r.nets)

    def metric(self, r, unit):
        return self.delay(r) if unit == "ps" else self.length(r)

    # ---------------------------------------------------------------- clearance
    def clear(self, layer, geom, nets, cls, replaced, own_gap):
        in_zone = any(z.intersects(geom) for z in self.zone_geoms)
        for (ly, g, own, oc, kind) in self.ix.near(layer, geom, pad=0.8):
            if kind == "edge":
                if geom.distance(g) < self.job.edge_clearance - 1e-4:
                    return False
                continue
            if isinstance(kind, tuple) and kind[1] in replaced:
                continue
            onet = own[1] if own[0] == "net" else None
            if onet in nets:
                # the net's own other copper: keep the meander gap (pads/vias of the net are fine)
                if kind == "pad" or kind == "via":
                    continue
                if geom.distance(g) < own_gap - 1e-4:
                    return False
                continue
            if onet is not None and onet == getattr(self, "partner", {}).get(next(iter(nets))):
                # de-skewing one track of a pair: its partner stays at the pair gap
                if geom.distance(g) < cls.gap_keep - 1e-4:
                    return False
                continue
            need = cls.clearance
            oc_cls = self.cls_of.get(onet)
            if oc_cls is not None:
                need = max(need, oc_cls.clearance)
                if not in_zone:
                    need = max(need, self.job.spacing(cls, oc_cls))
            if geom.distance(g) < need - 1e-4:
                return False
        return True

    # ---------------------------------------------------------------- meander geometry
    @staticmethod
    def accordion(a, b, s0, teeth, A, pitch, side):
        """Centreline points of an accordion along segment a->b starting at distance s0."""
        u = G.unit(G.sub(b, a))
        n = G.left(u)
        n = (n[0] * side, n[1] * side)
        pts = [a]
        s = s0
        for k in range(teeth):
            p0 = G.add(a, u, s)
            p1 = G.add(p0, n, A)
            p2 = G.add(p1, u, pitch / 2)
            p3 = G.add(p2, n, -A)
            pts += [p0, p1, p2, p3]
            s += pitch
        pts.append(b)
        return pts

    amax = 1.5

    def try_segment(self, r, segs, need, unit, partial=False):
        """Try to add ``need`` (ps or mm) to object r using one straight run. segs: [Track] (1 or 2)."""
        cls = r.cls
        t0 = segs[0]
        layer = t0.layer
        if r.is_pair:
            a = ((segs[0].a[0] + segs[1].a[0]) / 2, (segs[0].a[1] + segs[1].a[1]) / 2)
            b = ((segs[0].b[0] + segs[1].b[0]) / 2, (segs[0].b[1] + segs[1].b[1]) / 2)
            o = cls.pitch / 2
            hw = o + cls.width / 2
        else:
            a, b = t0.a, t0.b
            o = 0.0
            hw = t0.width / 2
        L = math.dist(a, b)
        per = self.si.pps(layer, cls.width) if unit == "ps" else 1.0
        need_mm = need / per
        gap = max(cls.meander_gap, cls.clearance)
        pitch = 2 * (2 * hw + gap)                 # one tooth: leg, gap, leg, gap
        rr = min(pitch / 4 - 1e-3, cls.rmax)       # fillet radius of the tooth corners
        if r.is_pair:
            rr = max(rr, o + 0.03)
        margin = rr + getattr(cls, "end_margin", 0.3) + hw                     # keep away from the segment ends (fillets of the route)
        usable = L - 2 * margin
        if usable < pitch:
            return None
        teeth_max = int(usable // pitch)
        replaced = {id(s) for s in segs}
        nets = set(r.nets)
        for teeth in range(1, teeth_max + 1):
            # gain of one tooth of height A with fillets: 2A - corner losses (4 corners of 90 deg)
            loss = 4 * (2 - math.pi / 2) * rr
            A = (need_mm + teeth * loss) / (2 * teeth)
            if A < 2 * rr + 0.05:
                A = 2 * rr + 0.05
            if A > self.amax:
                if teeth < teeth_max:
                    continue
                A = self.amax           # take what this run can give; the next run adds the rest
            width_used = teeth * pitch
            for side in (1, -1):
              for A in [A] + [A * f for f in (0.75, 0.5, 0.35) if A * f >= 2 * rr + 0.05 and partial]:
                for s0 in _positions(margin, L - margin - width_used, 9):
                    pts = self.accordion(a, b, s0, teeth, A, pitch, side)
                    prims = G.round_polyline(pts, lambda i, c, rgeo: min(rr, rgeo * 0.999))
                    if r.is_pair:
                        tracks = []
                        for seg, sd in zip(segs, self._pair_sides(segs, a, b)):
                            tl = self._mk(seg.net, layer, cls.width, [G.offset_prim(p, sd * o) for p in prims])
                            tl[0].a, tl[-1].b = seg.a, seg.b       # exact joins to the existing copper
                            tracks.append(tl)
                    else:
                        tracks = [self._mk(t0.net, layer, t0.width, prims)]
                    ok = True
                    for tl in tracks:
                        g = _union([tr.geom().buffer(tr.width / 2, 8) for tr in tl])
                        bump = g.difference(LineString([a, b]).buffer(hw + 1e-3))
                        if bump.is_empty:
                            continue
                        if not self.clear(layer, bump, nets, cls, replaced, gap):
                            ok = False
                            break
                    if not ok:
                        continue
                    gain = (sum(tr.length() for tr in tracks[0]) - math.dist(segs[0].a, segs[0].b)) * per
                    return tracks, gain
        return None

    def _pair_sides(self, segs, a, b):
        u = G.unit(G.sub(b, a))
        n = G.left(u)
        out = []
        for s in segs:
            m = ((s.a[0] + s.b[0]) / 2, (s.a[1] + s.b[1]) / 2)
            c = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            out.append(1 if (m[0] - c[0]) * n[0] + (m[1] - c[1]) * n[1] > 0 else -1)
        return out

    @staticmethod
    def _mk(net, layer, w, prims):
        out = []
        for p in prims:
            if p[0] == "L":
                if math.dist(p[1], p[2]) > 1e-6:
                    out.append(Track(net, layer, w, p[1], p[2]))
            else:
                out.append(Track(net, layer, w, p[1], p[3], p[2]))
        return out

    def straight_runs(self, r):
        """Candidate straight runs: single tracks, or P/N pairs of parallel segments of the same span."""
        if not r.is_pair:
            flight = getattr(self, "flight", None)     # de-skew: only copper between the pair's own pads counts
            return [[t] for t in sorted((t for t in self.b.tracks if t.net == r.nets[0] and not t.is_arc and
                                         (flight is None or flight(t))), key=lambda t: -t.length())]
        P, N = r.nets
        tp = [t for t in self.b.tracks if t.net == P and not t.is_arc and t.length() > 0.5]
        tn = [t for t in self.b.tracks if t.net == N and not t.is_arc and t.length() > 0.5]
        out = []
        for x in tp:
            for y in tn:
                if x.layer != y.layer:
                    continue
                ux = G.unit(G.sub(x.b, x.a))
                uy = G.unit(G.sub(y.b, y.a))
                if abs(ux[0] * uy[0] + ux[1] * uy[1]) < 0.9999:
                    continue
                if ux[0] * uy[0] + ux[1] * uy[1] < 0:
                    y = Track(y.net, y.layer, y.width, y.b, y.a)   # same direction
                d = abs((y.a[0] - x.a[0]) * ux[1] - (y.a[1] - x.a[1]) * ux[0])
                if abs(d - r.cls.pitch) > 0.003:
                    continue
                # same span (the router's offset segments start and end on the same normal)
                if abs((y.a[0] - x.a[0]) * ux[0] + (y.a[1] - x.a[1]) * ux[1]) > 0.01 or abs(x.length() - y.length()) > 0.01:
                    continue
                orig_y = next(t for t in tn if (t.a, t.b) in ((y.a, y.b), (y.b, y.a)))
                out.append(((x, orig_y), (x, y)))
        out.sort(key=lambda p: -p[0][0].length())
        return out

    def lengthen(self, r, need, unit):
        """Insert meanders until ``need`` is added (approximately). Returns what was added.
        A single net that still lacks a little after the regular meanders gets small bumps
        (legs two widths apart, close to corners): they fit runs of little more than 1 mm."""
        added = self._lengthen(r, need, unit)
        tol = 0.5 * (1.0 if unit == "ps" else 0.15)
        if added < need - tol and not r.is_pair and getattr(r.cls, "end_margin", 0.3) > 0.1:
            import copy
            from .job import RNet
            sc = copy.copy(r.cls)
            sc.meander_gap = min(sc.meander_gap, max(2 * sc.width, 0.2))
            sc.end_margin = 0.1
            r2 = RNet(r.id, r.name, sc, r.nets, r.pads)
            r2.own_id = r.own_id
            saved = {n: self.cls_of.get(n) for n in r.nets}
            for n in r.nets:
                self.cls_of[n] = sc
            try:
                added += self._lengthen(r2, need - added, unit)
            finally:
                for n, c in saved.items():
                    self.cls_of[n] = c
        return added

    def _lengthen(self, r, need, unit):
        added = 0.0
        for it in range(16):
            if added >= need - 0.5 * (1.0 if unit == "ps" else 0.15):
                break
            done = False if it < 1 else None      # after the first round, partial meanders are allowed
            for run in self.straight_runs(r) * 2:
                partial = done is None
                if r.is_pair:
                    orig, aligned = run
                    if any(id(s) not in {id(t) for t in self.b.tracks} for s in orig):
                        continue
                    res = self.try_segment(r, list(aligned), need - added, unit, partial)
                    segs = list(orig)
                else:
                    if id(run[0]) not in {id(t) for t in self.b.tracks}:
                        continue
                    res = self.try_segment(r, run, need - added, unit, partial)
                    segs = run
                if res is None:
                    continue
                tracks, gain = res
                if gain <= 0.2 * (1.0 if unit == "ps" else 0.03) or gain > (need - added) * 1.6 + 2:
                    continue
                self._replace(segs, tracks)
                added += gain
                done = True
                break
            if done is not True and it >= 1:
                break
        return added

    def deskew(self, r, limit):
        """Lengthen the shorter track of pair ``r`` with small meanders on its outer side until
        the P/N skew is within ``limit`` (mm). Returns (skew before, skew after)."""
        import copy
        from .job import RNet
        from .check import _way_between

        def flight_len(k):
            # a net that goes on beyond the pair's pads (termination): the way between those pads
            n = r.nets[k]
            pads = [e[k] for e in r.pads]
            way = _way_between(self.b, n, pads[0], pads[-1]) if len(pads) >= 2 and sum(1 for p in self.b.pads if p.net == n) > 2 else None
            if way is None:
                return sum(t.length() for t in self.b.tracks if t.net == n), None
            return sum(t.length() for t in self.b.tracks if id(t) in way[0]), way[0]
        (l0, w0), (l1, w1) = flight_len(0), flight_len(1)
        if (w0 is None) != (w1 is None):
            l0, l1 = (sum(t.length() for t in self.b.tracks if t.net == n) for n in r.nets)
            w0 = w1 = None
        d = l0 - l1
        if abs(d) <= limit:
            return d, d
        wshort = w1 if d > 0 else w0
        short, other = (r.nets[1], r.nets[0]) if d > 0 else (r.nets[0], r.nets[1])
        sc = copy.copy(r.cls)
        sc.pair = False
        sc.gap_keep = r.cls.gap - 0.004
        sc.gap = 0.0
        # a skew bump is one small tooth of a single track: its legs only need the pair's own gap
        sc.meander_gap = max(r.cls.gap, 2 * r.cls.width)
        sc.clearance = min(sc.clearance, sc.meander_gap)
        sc.end_margin = 0.1
        # small corners, so that the smallest tooth adds no more than what is missing
        sc.rmax = min(sc.rmax, max(0.04, min(0.1, (abs(d) - 0.4 * limit - 0.1) / 2.28)))
        r2 = RNet(-r.id, short, sc, (short,), [])
        self.partner = {short: other}
        self.cls_of_saved = self.cls_of.get(short)
        self.cls_of[short] = sc
        before = sum(t.length() for t in self.b.tracks if t.net == short)
        if wshort is not None:
            # bumps go on the flight only; a track that replaces a flight track is on the flight too
            others = {id(t) for t in self.b.tracks if t.net == short and id(t) not in wshort}
            self.flight = lambda t: id(t) not in others
        try:
            self.lengthen(r2, abs(d) - 0.4 * limit, "mm")
        finally:
            self.flight = None
        self.cls_of[short] = self.cls_of_saved
        self.partner = {}
        added = sum(t.length() for t in self.b.tracks if t.net == short) - before
        return d, d - added if d > 0 else d + added

    def _replace(self, segs, tracks):
        ids = {id(s) for s in segs}
        self.b.tracks = [t for t in self.b.tracks if id(t) not in ids]
        # remove from the s-expression tree too
        keys = {(s.net, s.layer, round(s.a[0], 4), round(s.a[1], 4), round(s.b[0], 4), round(s.b[1], 4)) for s in segs}
        keys |= {(s.net, s.layer, round(s.b[0], 4), round(s.b[1], 4), round(s.a[0], 4), round(s.a[1], 4)) for s in segs}
        from .sexpr import get
        keep = []
        for c in self.b.tree:
            if isinstance(c, list) and c and c[0] == "segment":
                st, en = get(c, "start"), get(c, "end")
                k = (self.b.net_of(c), str(get(c, "layer")[1]), round(float(st[1]), 4), round(float(st[2]), 4),
                     round(float(en[1]), 4), round(float(en[2]), 4))
                if k in keys:
                    continue
            keep.append(c)
        self.b.tree[:] = keep
        for o in list(self.ix.obj):
            ob = self.ix.obj.get(o)
            if ob and isinstance(ob[4], tuple) and ob[4][1] in ids:
                del self.ix.obj[o]
        for tl in tracks:
            for t in tl:
                self.b.add_track(t)
                self._add_track(t)

    # ---------------------------------------------------------------- groups
    def run(self, max_ref_shift=60.0, aim=0.6):
        rep = []
        byid = {r.id: r for r in self.job.rnets}
        for gr in self.job.groups:
            unit = gr.unit
            mem = [byid[m] for m in gr.members if m != gr.ref]
            vals = {r.id: self.metric(r, unit) for r in mem}
            if gr.fixed_value is not None:
                ref_val = gr.fixed_value
                refobj = None
            elif gr.fixed_ref:
                fr = []
                for n in gr.fixed_ref:
                    ts = [t for t in self.b.tracks if t.net == n]
                    if unit == "ps":
                        fr.append(self.si.net_delay(n, ts, [v for v in self.b.vias if v.net == n], [p for p in self.b.pads if p.net == n]))
                    else:
                        fr.append(sum(t.length() for t in ts))
                ref_val = sum(fr) / len(fr)
                refobj = None
            elif gr.ref >= 0:
                refobj = byid[gr.ref]
                ref_val = self.metric(refobj, unit)
            elif gr.trim:
                from .route import trim_target
                refobj = None
                ref_val = trim_target(vals.values(), gr.tolerance)
            else:
                refobj = None
                ref_val = max(vals.values())
            tol = gr.tolerance
            off = {k: v - (ref_val + gr.offset) for k, v in vals.items()}
            # the reference follows the longest member that is not a long outlier (those are
            # rerouted shorter by mars finish, not chased with the reference)
            from .route import trim_target
            hi = trim_target(off.values(), tol) if refobj is not None else max(off.values())
            shift = 0.0
            if hi > tol * aim and refobj is not None:
                shift = min(hi - tol * aim, max_ref_shift)
                got = self.lengthen(refobj, shift, unit)
                self.log("  %s: reference %s lengthened by %.1f %s (wanted %.1f)" % (gr.name, refobj.name, got, unit, shift))
                shift = got
            target_lo = shift - tol * aim
            short = 0
            for r in mem:
                o = off[r.id]
                if o < target_lo:
                    want = target_lo - o
                    got = self.lengthen(r, want, unit)
                    if got < want - (1.0 if unit == "ps" else 0.15):
                        short += 1
                        self.log("  %s: %s added %.1f of %.1f %s" % (gr.name, r.name, got, want, unit))
            over = [r.name for r in mem if off[r.id] > shift + tol]
            for nm in over:
                self.log("  %s: %s is above the window (the reference could not be lengthened enough)" % (gr.name, nm))
            rep.append((gr.name, shift, short + len(over)))
        return rep


def _positions(lo, hi, n):
    if hi < lo:
        return []
    if n <= 1 or hi - lo < 1e-6:
        return [lo]
    mid = (lo + hi) / 2
    out = [mid]
    for k in range(1, n // 2 + 1):
        d = (hi - lo) / 2 * k / (n // 2)
        out += [mid - d, mid + d]
    return out


def _union(gs):
    from shapely.ops import unary_union
    return unary_union(gs)


def tune_board(job, board_path, out_path, log=print, max_ref_shift=60.0, aim=0.6):
    b = Board(board_path)
    tu = Tuner(job, b, log=log)
    rep = tu.run(max_ref_shift=max_ref_shift, aim=aim)
    b.save(out_path)
    return rep


def deskew_board(job, board_path, out_path, limit=1.0, log=print):
    """Bring every pair of the job within ``limit`` mm of P/N skew on a routed board."""
    b = Board(board_path)
    tu = Tuner(job, b, log=log)
    res = []
    for r in job.rnets:
        if r.is_pair:
            before, after = tu.deskew(r, limit * 0.7)
            if before != after:
                log("  %s: P/N skew %.2f -> %.2f mm" % (r.name, before, after))
            res.append((r.name, before, after))
    b.save(out_path)
    return res
