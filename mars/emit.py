"""Turn core paths into KiCad tracks: polylines, fillets on every corner, pair offsets, vias.

Single nets: the routed cell path becomes an octilinear polyline per layer,
and every corner gets the largest tangent arc (up to the class ``rmax``) that
keeps the DRC clearances.

Pairs: the core routes the pair's centreline. The centreline is filleted
first, then offset by +/- (width + gap) / 2, so the two tracks turn on
concentric arcs and stay exactly ``gap`` apart round every bend. Short stubs
connect the offset curves to the pads and pair vias; their joints are
filleted per track.
"""

import collections
import math

from shapely.geometry import LineString, Point

from . import geom as G
from .board import Track, Via


# ---------------------------------------------------------------- copper index
class CuIndex:
    CELL = 1.0

    def __init__(self):
        self.h = collections.defaultdict(set)
        self.obj = {}
        self.by_owner = collections.defaultdict(list)
        self.n = 0

    def _cells(self, layer, b, pad=0.0):
        x0, y0, x1, y1 = b
        for cx in range(int(math.floor((x0 - pad) / self.CELL)), int(math.floor((x1 + pad) / self.CELL)) + 1):
            for cy in range(int(math.floor((y0 - pad) / self.CELL)), int(math.floor((y1 + pad) / self.CELL)) + 1):
                yield (layer, cx, cy)

    def add(self, layer, geom, owner, clr, kind="cu"):
        i = self.n
        self.n += 1
        self.obj[i] = (layer, geom, owner, clr, kind)
        for k in self._cells(layer, geom.bounds):
            self.h[k].add(i)
        self.by_owner[owner].append(i)
        return i

    def remove_owner(self, owner):
        for i in self.by_owner.pop(owner, []):
            o = self.obj.pop(i, None)
            if o is None:
                continue
            for k in self._cells(o[0], o[1].bounds):
                self.h[k].discard(i)

    def near(self, layer, geom, pad=0.6):
        out = set()
        for k in self._cells(layer, geom.bounds, pad):
            out |= self.h.get(k, set())
        return [self.obj[i] for i in out if i in self.obj]


class Emitter:
    def __init__(self, job, grid, log=print):
        self.job, self.g, self.log = job, grid, log
        self.L = job.layers
        self.ix = CuIndex()
        self.edge_clr = job.edge_clearance
        self.zone_geoms = {zi: z.geom for zi, z in enumerate(job.zones, start=1)}
        self.cls_of = {r.id: r.cls for r in job.rnets}
        cl = list(job.classes.values())
        self.max_spacing = max([job.spacing(a, b) for a in cl for b in cl] + [0.0])
        self._static()

    # ---------------------------------------------------------------- helpers
    def xy(self, x, y):
        return (self.g.x0 + x * self.g.res, self.g.y0 + y * self.g.res)

    def zone_rule(self, cls, geom):
        """(width, clearance) of class cls for copper ``geom`` (smallest rule of the zones it touches)."""
        w, c = cls.width, cls.clearance
        for zi, (zw, zc) in cls.zones.items():
            zg = self.zone_geoms.get(zi)
            if zg is not None and zg.intersects(geom):
                w, c = min(w, zw), min(c, zc)
        return w, c

    def _static(self):
        b, job = self.job.board, self.job
        routed = {n for r in job.rnets for n in r.nets}
        self.owner_of = {n: ("r", r.id) for r in job.rnets for n in r.nets}
        for p in b.pads:
            own = self.owner_of.get(p.net, ("net", p.net))
            for ly in p.layers:
                self.ix.add(ly, p.geom, own, 0.0, "pad")
        for t in b.tracks:
            if job.clear_existing and t.net in routed:
                continue
            g = t.geom().buffer(t.width / 2, 8)
            self.ix.add(t.layer, g, self.owner_of.get(t.net, ("net", t.net)), 0.0, "track")
        for v in b.vias:
            if job.clear_existing and v.net in routed:
                continue
            g = Point(v.x, v.y).buffer(v.size / 2, 16)
            for ly in b.copper:
                self.ix.add(ly, g, self.owner_of.get(v.net, ("net", v.net)), 0.0, "via")
        # drilled holes (copper-to-hole clearance to other nets)
        for p in b.pads:
            if p.drill > 0:
                own = self.owner_of.get(p.net, ("net", p.net or ("npth", id(p))))
                for ly in b.copper:
                    self.ix.add(ly, Point(p.x, p.y).buffer(p.drill / 2, 16), own, 0.0, "hole")
        for v in b.vias:
            if job.clear_existing and v.net in routed:
                continue
            for ly in b.copper:
                self.ix.add(ly, Point(v.x, v.y).buffer(v.drill / 2, 16), self.owner_of.get(v.net, ("net", v.net)), 0.0, "hole")
        if b.outline is not None:
            bd = b.outline.boundary
            for ly in b.copper:
                self.ix.add(ly, bd, ("edge",), self.edge_clr, "edge")

    def clear(self, layer, geom, owners, myclr, partner=None, partner_need=0.0, mycls=None):
        """True if ``geom`` keeps its clearances on ``layer``. ``owners``: owners to ignore.
        ``mycls``: the class of the copper being placed, for spacing rules between classes."""
        in_zone = mycls is not None and any(z.intersects(geom) for z in self.zone_geoms.values())
        for (ly, g, own, oc, kind) in self.ix.near(layer, geom, pad=0.6 + self.max_spacing):
            if own in owners:
                continue
            d = geom.distance(g)
            if kind == "edge":
                need = self.edge_clr
            elif kind == "hole":
                need = self.job.hole_copper
            elif partner is not None and own == partner:
                need = partner_need
            else:
                need = max(myclr, oc)
                if mycls is not None and not in_zone and own[0] == "r" and own[1] in self.cls_of:
                    need = max(need, self.job.spacing(mycls, self.cls_of[own[1]]))
            if d < need - 1e-4:
                return False
        return True

    # ---------------------------------------------------------------- paths -> runs
    def runs(self, path):
        """Split a core path into same-layer runs and via points.
        Returns (runs, vias): runs = [(layer, [xy...])], vias = [xy] between runs."""
        pieces, cur = [], []
        for p in path:
            if p[0] < 0:
                if cur:
                    pieces.append(cur)
                cur = []
            else:
                cur.append(p)
        if cur:
            pieces.append(cur)
        out = []
        for pc in pieces:
            runs, vias = [], []
            run = [pc[0]]
            for a, b in zip(pc, pc[1:]):
                if b[0] != a[0] and (b[1], b[2]) == (a[1], a[2]):
                    runs.append(run)
                    vias.append(self.xy(a[1], a[2]))
                    run = [b]
                else:
                    run.append(b)
            runs.append(run)
            out.append(([(r[0][0], [self.xy(q[1], q[2]) for q in r]) for r in runs], vias))
        return out

    # ---------------------------------------------------------------- single nets
    def emit_single(self, rn, path):
        cls = rn.cls
        own = ("r", rn.id)
        tracks, vias = [], []
        for runs, vpts in self.runs(path):
            for (li, pts) in runs:
                layer = self.L[li]
                if len(pts) < 2:
                    continue
                prims = self.round_pts(pts, layer, cls, {own}, cls.rmax if self.job.round else 0)
                tracks += self.to_tracks(prims, layer, rn.nets[0], cls)
            for v in vpts:
                vias.append(Via(rn.nets[0], v[0], v[1], cls.via_size, cls.via_drill))
        return tracks, vias

    def round_pts(self, pts, layer, cls, owners, rmax, partner=None, partner_need=0.0, w_override=None):
        def rfor(i, c, rgeo):
            r = min(rmax, rgeo)
            if r <= 0:
                return None
            while r >= 0.005:
                T1, M, T2, C, sgn = G.fillet(c, r)
                g = LineString(G.arc_pts(C, r, math.atan2(T1[1] - C[1], T1[0] - C[0]),
                                         math.atan2(T2[1] - C[1], T2[0] - C[0]), sgn))
                w, k = self.zone_rule(cls, g)
                w = w_override or w
                if self.clear(layer, g.buffer(w / 2, 16), owners, k, partner, partner_need, mycls=cls):
                    return r
                r *= 0.7
            return min(0.01, rgeo)   # tiny arc: within microns of the corner the router placed
        return G.round_polyline(pts, rfor)

    def to_tracks(self, prims, layer, net, cls, width=None):
        out = []
        for p in prims:
            g = LineString(G.prim_pts(p))
            w = width or self.zone_rule(cls, g)[0]
            if p[0] == "L":
                out.append(Track(net, layer, w, p[1], p[2]))
            else:
                out.append(Track(net, layer, w, p[1], p[3], p[2]))
        return out

    # ---------------------------------------------------------------- pairs
    def emit_pair(self, rn, path, imp0, imp1):
        cls = rn.cls
        P, Nn = rn.nets
        o = cls.pitch / 2
        own = ("r", rn.id)
        pieces = self.runs(path)
        if len(pieces) != 1:
            raise ValueError("pair %s: expected one path piece, got %d" % (rn.name, len(pieces)))
        runs, vpts = pieces[0]
        (p0, n0), (p1, n1) = rn.pads[0], rn.pads[-1]
        # extend the centreline from each launch point back to the pads' edge, along the normal
        # to the P-N axis: the offset tracks then arrive square to the pad pair and fan in
        runs = [list(r) for r in runs]
        runs[0][1] = [_launch_q(p0, n0, runs[0][1][0])] + runs[0][1]
        runs[-1][1] = runs[-1][1] + [_launch_q(p1, n1, runs[-1][1][-1])]
        # P side relative to the first travel direction
        first = runs[0][1]
        u0 = self._dir(first, 0)
        s = 1 if _dot(G.left(u0), G.sub((p0.x, p0.y), first[0])) > 0 else -1
        tracks, vias = [], []
        pv = cls.pair_via_pitch / 2
        # centreline -> rounded primitives per run
        cprims = []
        vkeep = pv + cls.width
        for ri, (li, pts) in enumerate(runs):
            layer = self.L[li]
            pts = G.merge_collinear(pts)
            if len(pts) < 2:
                pts = [pts[0], pts[0]]
            keep = (vkeep if ri > 0 else 0.0, vkeep if ri < len(runs) - 1 else 0.0)
            if len(pts) > 2:   # pairs are always finished with concentric arcs (offsetting a sharp corner would kink)
                prims = self.round_centre(pts, layer, cls, own, o, keep)
            else:
                prims = [("L", a, b) for a, b in zip(pts, pts[1:]) if math.dist(a, b) > 1e-9]
            cprims.append((layer, pts, prims))
        # build P/N track paths run by run: stub/jog points + offset curve
        for side, net, pads in ((s, P, (p0, p1)), (-s, Nn, (n0, n1))):
            for ri, (layer, pts, prims) in enumerate(cprims):
                d = side * o
                body = [G.offset_prim(p, d) for p in prims] if prims else []
                uin = self._dir(pts, 0)
                uout = self._dir(pts, -1)
                start_off = G.add(pts[0], G.left(uin), d)
                end_off = G.add(pts[-1], G.left(uout), d)
                # where this run starts / ends for this track
                if ri == 0:
                    a = (pads[0].x, pads[0].y)
                else:
                    vin = vpts[ri - 1]
                    ul = self._dir(cprims[ri - 1][1], -1)
                    a = G.add(vin, G.left(ul), side * pv)
                if ri == len(cprims) - 1:
                    b = (pads[1].x, pads[1].y)
                else:
                    a_v = vpts[ri]
                    b = G.add(a_v, G.left(uout), side * pv)
                head = [a, start_off] if math.dist(a, start_off) > 1e-6 else []
                tail = [end_off, b] if math.dist(end_off, b) > 1e-6 else []
                prims_t = self.join_stubs(head, body, tail, layer, cls, own, net, side)
                tracks += self.to_tracks(prims_t, layer, net, cls, width=cls.width)
                if ri < len(cprims) - 1:
                    vias.append(Via(net, b[0], b[1], cls.via_size, cls.via_drill))
            # implicit via-in-pad at the ends
            if imp0:
                vias.append(Via(net, pads[0].x, pads[0].y, cls.via_size, cls.via_drill))
            if imp1:
                vias.append(Via(net, pads[1].x, pads[1].y, cls.via_size, cls.via_drill))
        return tracks, vias

    @staticmethod
    def _dir(pts, end):
        if len(pts) < 2:
            return (1.0, 0.0)
        if end == 0:
            for q in pts[1:]:
                if math.dist(q, pts[0]) > 1e-9:
                    return G.unit(G.sub(q, pts[0]))
        else:
            for q in reversed(pts[:-1]):
                if math.dist(q, pts[-1]) > 1e-9:
                    return G.unit(G.sub(pts[-1], q))
        return (1.0, 0.0)

    def round_centre(self, pts, layer, cls, own, o, keep=(0.0, 0.0)):
        rmax = cls.rmax
        floor_inner = max(self.job.rmin, 0.005)

        def rfor(i, c, rgeo):
            r = min(rmax, rgeo)
            while r - o >= floor_inner:
                T1, M, T2, C, sgn = G.fillet(c, r)
                a0 = math.atan2(T1[1] - C[1], T1[0] - C[0])
                a1 = math.atan2(T2[1] - C[1], T2[0] - C[0])
                ok = True
                for rr in (r - o, r + o):
                    g = LineString(G.arc_pts(C, rr, a0, a1, sgn)).buffer(cls.width / 2, 16)
                    if not self.clear(layer, g, {own}, self.zone_rule(cls, g)[1], mycls=cls):
                        ok = False
                        break
                if ok:
                    return r
                r *= 0.75
            # cannot fit concentric arcs: tightest inner radius that keeps clearance
            r = o + floor_inner
            return r if r <= rgeo else None
        return G.round_polyline(pts, rfor, end_keep=keep)

    def join_stubs(self, head, body, tail, layer, cls, own, net, side):
        """Concatenate stub polylines with the offset body and fillet the joints per track."""
        partner = None   # partner shares the owner; checked by the pair construction itself
        # expand into a primitive list, then fillet consecutive line/line joints
        prims = []
        if head:
            prims.append(("L", head[0], head[1]))
        prims += body
        if tail:
            prims.append(("L", tail[0], tail[1]))
        # merge consecutive collinear lines
        merged = []
        for p in prims:
            if merged and p[0] == "L" and merged[-1][0] == "L":
                a, b = merged[-1][1], merged[-1][2]
                c = p[2]
                u, v = G.sub(b, a), G.sub(c, b)
                if abs(u[0] * v[1] - u[1] * v[0]) < 1e-9 and _dot(u, v) >= 0:
                    merged[-1] = ("L", a, c)
                    continue
            merged.append(p)
        prims = merged
        out = []
        i = 0
        while i < len(prims):
            p = prims[i]
            if p[0] == "L" and i + 1 < len(prims) and prims[i + 1][0] == "L":
                q = prims[i + 1]
                c = G.corner(p[1], p[2], q[2])
                if c is not None:
                    lp = c["l1"] * (0.999 if not out or out[-1][0] != "L" else 0.5)
                    lq = c["l2"] * (0.5 if i + 2 < len(prims) and prims[i + 2][0] == "L" else 0.999)
                    rgeo = min(lp, lq) / math.tan(c["turn"] / 2)
                    r = min(cls.rmax, rgeo)
                    done = False
                    while r >= 0.005:
                        T1, M, T2, C, sgn = G.fillet(c, r)
                        g = LineString(G.arc_pts(C, r, math.atan2(T1[1] - C[1], T1[0] - C[0]),
                                                 math.atan2(T2[1] - C[1], T2[0] - C[0]), sgn)).buffer(cls.width / 2, 16)
                        if self.clear(layer, g, {own}, self.zone_rule(cls, g)[1], mycls=cls):
                            out.append(("L", p[1], T1))
                            out.append(("A", T1, M, T2, C, r, sgn))
                            prims[i + 1] = ("L", T2, q[2])
                            done = True
                            break
                        r *= 0.7
                    if not done and rgeo > 1e-4:
                        r = min(0.01, rgeo)
                        T1, M, T2, C, sgn = G.fillet(c, r)
                        out.append(("L", p[1], T1))
                        out.append(("A", T1, M, T2, C, r, sgn))
                        prims[i + 1] = ("L", T2, q[2])
                        done = True
                    if done:
                        i += 1
                        continue
            out.append(p)
            i += 1
        return [p for p in out if not (p[0] == "L" and math.dist(p[1], p[2]) < 1e-7)]

    # ---------------------------------------------------------------- all
    def emit_all(self, paths):
        """paths: {rnet id: (ok, path, imp0, imp1)}. Returns tracks, vias, per-net info."""
        # first, every routed object's straight geometry goes into the index (others see it)
        for rn in self.job.rnets:
            ok, path, i0, i1 = paths.get(rn.id, (0, [], 0, 0))
            if not ok:
                continue
            w = rn.cls.pitch + rn.cls.width if rn.is_pair else rn.cls.width
            for runs, vpts in self.runs(path):
                for li, pts in runs:
                    if len(pts) >= 2:
                        g = LineString(G.merge_collinear(pts)).buffer(w / 2, 8)
                    else:
                        g = Point(pts[0]).buffer(w / 2, 8)
                    self.ix.add(self.L[li], g, ("r", rn.id), self.zone_rule(rn.cls, g)[1])
                for v in vpts:
                    vr = rn.cls.pair_via_pitch / 2 + rn.cls.via_size / 2 if rn.is_pair else rn.cls.via_size / 2
                    for ly in self.job.board.copper:
                        self.ix.add(ly, Point(v).buffer(vr, 16), ("r", rn.id), rn.cls.clearance)
                        self.ix.add(ly, Point(v).buffer(vr - rn.cls.via_size / 2 + rn.cls.via_drill / 2, 16), ("r", rn.id), 0.0, "hole")
        tracks, vias, info = [], [], {}
        for rn in self.job.rnets:
            ok, path, i0, i1 = paths.get(rn.id, (0, [], 0, 0))
            if not ok:
                info[rn.id] = dict(ok=False)
                continue
            if rn.is_pair:
                t, v = self.emit_pair(rn, path, i0, i1)
            else:
                t, v = self.emit_single(rn, path)
            own = ("r", rn.id)
            self.ix.remove_owner(own)
            for tr in t:
                self.ix.add(tr.layer, tr.geom().buffer(tr.width / 2, 16), own, self.zone_rule(rn.cls, tr.geom())[1])
            for vv in v:
                for ly in self.job.board.copper:
                    self.ix.add(ly, Point(vv.x, vv.y).buffer(vv.size / 2, 16), own, rn.cls.clearance)
                    self.ix.add(ly, Point(vv.x, vv.y).buffer(vv.drill / 2, 16), own, 0.0, "hole")
            tracks += t
            vias += v
            lens = {n: sum(tr.length() for tr in t if tr.net == n) for n in rn.nets}
            info[rn.id] = dict(ok=True, lengths=lens, vias=sum(1 for vv in v if vv.net == rn.nets[0]),
                               length=sum(lens.values()) / len(lens))
        return tracks, vias, info


def _launch_q(pp, pn, E):
    """Point on the pads' centre line (normal to the P-N axis) at the pad edge, on E's side."""
    mx, my = (pp.x + pn.x) / 2, (pp.y + pn.y) / 2
    ax, ay = pn.x - pp.x, pn.y - pp.y
    la = math.hypot(ax, ay) or 1.0
    nx, ny = ay / la, -ax / la
    ext = 0.0
    for p in (pp, pn):
        for gg in getattr(p.geom, "geoms", [p.geom]):
            for (qx, qy) in gg.exterior.coords:
                ext = max(ext, abs((qx - p.x) * nx + (qy - p.y) * ny))
    sg = 1 if (E[0] - mx) * nx + (E[1] - my) * ny >= 0 else -1
    return (mx + sg * nx * ext, my + sg * ny * ext)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1]


def read_paths(fn):
    out = {}
    with open(fn) as f:
        lines = f.read().split("\n")
    i = 0
    while i < len(lines):
        if not lines[i].strip():
            i += 1
            continue
        rid, ok, pl, i0, i1 = map(int, lines[i].split())
        pts = [tuple(map(int, lines[i + 1 + k].split())) for k in range(pl)]
        out[rid] = (ok, pts, i0, i1)
        i += 1 + pl
    return out
