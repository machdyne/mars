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
import os

from shapely.geometry import LineString, Point
from shapely.strtree import STRtree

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
        self.fixed = 0          # entries below this index are the board itself and are never removed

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
        """Drop what was added for ``owner`` after the board's own copper (its pads and kept tracks stay)."""
        ids = self.by_owner.get(owner, [])
        self.by_owner[owner] = [i for i in ids if i < self.fixed]
        for i in ids:
            if i < self.fixed:
                continue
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
        self.pair_defects = []          # (id, name, x, y, what): pairs whose finished copper breaks a rule
        self.gates = []
        self.crossed_gates = []        # (pair id, name, gate point): stubs that have to cross there                 # trunk ends of pairs with pair_escape = "stubs"
        self.fan_failures = []          # (pair name, arrival point) of split ends without a legal fan
        self.edge_clr = job.edge_clearance
        self.lead_depth = 0.1             # mm: a track end closer than this to its pad's edge is led on
        self.zone_geoms = {zi: z.geom for zi, z in enumerate(job.zones, start=1)}
        self.cls_of = {r.id: r.cls for r in job.rnets}
        cl = list(job.classes.values())
        self.max_spacing = max([job.spacing(a, b) for a in cl for b in cl] + [0.0])
        self._static()
        self.ix.fixed = self.ix.n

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
        self.owner_of = {n: ("r", r.owner) for r in job.rnets for n in r.nets}
        for p in b.pads:
            own = self.owner_of.get(p.net, ("net", p.net))
            for ly in p.layers:
                self.ix.add(ly, p.geom, own, 0.0, "pad")
        for t in b.tracks:
            if job.clear_existing and t.net in routed and t.net not in job.keep_nets:
                continue
            g = t.geom().buffer(t.width / 2, 8)
            mg = job.margin_of(t.net) if t.net not in routed else 0.0
            self.ix.add(t.layer, g.buffer(mg, 8) if mg else g, self.owner_of.get(t.net, ("net", t.net)), 0.0, "track")
        for v in b.vias:
            if job.clear_existing and v.net in routed and v.net not in job.keep_nets:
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
            if job.clear_existing and v.net in routed and v.net not in job.keep_nets:
                continue
            for ly in b.copper:
                self.ix.add(ly, Point(v.x, v.y).buffer(v.drill / 2, 16), self.owner_of.get(v.net, ("net", v.net)), 0.0, "hole")
        for p_, vs_, vd_ in job.reserved_pads():
            for ly in b.copper:
                self.ix.add(ly, Point(p_.x, p_.y).buffer(vs_ / 2, 16), ("net", "reserved:" + p_.net), 0.0, "via")
        for net, (kts, kvs) in getattr(job, "kept", {}).items():
            own = self.owner_of.get(net, ("net", net))
            for t in kts:
                self.ix.add(t.layer, t.geom().buffer(t.width / 2, 8), own, 0.0, "track")
            for v in kvs:
                for ly in b.copper:
                    self.ix.add(ly, Point(v.x, v.y).buffer(v.size / 2, 16), own, 0.0, "via")
                    self.ix.add(ly, Point(v.x, v.y).buffer(v.drill / 2, 16), own, 0.0, "hole")
        if b.outline is not None:
            bd = b.outline.boundary
            for ly in b.copper:
                self.ix.add(ly, bd, ("edge",), self.edge_clr, "edge")

    def clear(self, layer, geom, owners, myclr, partner=None, partner_need=0.0, mycls=None, margin=0.0):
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
                if kind == "via":                       # board-wide via-to-track rule (rounding a track)
                    need = max(need, self.job.via_track_clearance)
                if mycls is not None and not in_zone and own[0] == "r" and own[1] in self.cls_of \
                        and self.job.spacing_mode != "soft":
                    need = max(need, self.job.spacing(mycls, self.cls_of[own[1]]))
            if d < need - 1e-4 + (margin if kind not in ("edge", "hole") and own != partner else 0.0):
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
        own = ("r", rn.owner)
        tracks, vias = [], []
        cuts = getattr(self.job, "cuts", {}).get(rn.nets[0], [])
        if rn.gate is not None:
            cuts = [(rn.gate[0], rn.gate[1], rn.gate[2], None)]
            self.job.cut_dir[(rn.nets[0], rn.gate[0], round(rn.gate[1], 6), round(rn.gate[2], 6))] = rn.gate[3]
        pieces = self.runs(path)
        if cuts:
            # land exactly on the cut ends of kept escapes (the grid cell is within half a cell)
            def snap(li, pt):
                """[cut, a short lead along the kept track's direction] for an end near a cut end."""
                best = min(((math.dist(pt, (x, y)), (x, y), ly) for ly, x, y, _ in cuts if ly in (self.L[li], None)), default=None)
                if not best or best[0] >= 4.5 * self.g.res:
                    return [pt]
                c = best[1]
                u = self.job.cut_dir.get((rn.nets[0], best[2], round(c[0], 6), round(c[1], 6)))
                if u is None:
                    return [c]
                if rn.gate is not None and math.dist(pt, c) < math.dist(pt, (c[0] + u[0] * rn.gate[4] * self.g.res, c[1] + u[1] * rn.gate[4] * self.g.res)):
                    return [c]                       # the stub starts at the gate point itself (no room beyond it)
                # continue the kept track straight for a moment, so the joint has no corner
                k_ = rn.gate[4] if rn.gate is not None else 2        # (a gate: on the trunk's own lead, see emit_pair)
                return [c, (c[0] + u[0] * k_ * self.g.res, c[1] + u[1] * k_ * self.g.res)]
            for runs, vpts in pieces:
                if runs and len(runs[0][1]) >= 1:
                    runs[0] = (runs[0][0], snap(runs[0][0], runs[0][1][0]) + list(runs[0][1][1:]))
                if runs and len(runs[-1][1]) >= 1:
                    runs[-1] = (runs[-1][0], list(runs[-1][1][:-1]) + list(reversed(snap(runs[-1][0], runs[-1][1][-1]))))
        for runs, vpts in pieces:
            for (li, pts) in runs:
                layer = self.L[li]
                if len(pts) < 2:
                    continue
                pts = despike(list(pts))
                if any(k[0] == rn.id and k[1] == layer for k in getattr(self, "nudges", ())):
                    pts = self.nudged(rn.id, layer, _vertices(pts))
                pts = self.into_pads(rn.nets[0], layer, pts)
                prims = self.round_pts(pts, layer, cls, {own}, cls.rmax if self.job.round else 0)
                prims = self.arc_ends_in_pads(prims, rn.nets[0], layer)
                if rn.gate is not None:
                    # a stub leaves the trunk's lead with an arc; one of a few microns (no room
                    # for more) is a line to KiCad's eye, and as an arc it is reported as dangling
                    for k_ in ((0, -1) if len(prims) > 1 else (0,)):
                        if prims and prims[k_][0] != "L":
                            q_ = G.prim_pts(prims[k_])
                            if LineString(q_).length < 0.02:
                                prims[k_] = ("L", q_[0], q_[-1])
                tracks += self.to_tracks(prims, layer, rn.nets[0], cls)
            for v in vpts:
                vias.append(Via(rn.nets[0], v[0], v[1], cls.via_size, cls.via_drill))
        return tracks, vias

    # ---------------------------------------------------------------- diagonal neighbours
    def plan_nudges(self, paths):
        """Two parallel diagonal tracks an odd number of cells apart are closer than the grid test
        in the core sees: their cells are r apart, the copper sqrt(r^2 - res^2/2) (0.0975 mm for a
        0.100 mm rule with 0.15 mm tracks). Forbidding that in the core costs a routing channel
        where tracks are packed at the rule, so it is put right here instead: one of the two
        diagonals is moved sideways by the few microns that are missing, its ends sliding along
        the segments next to it. Fills self.nudges."""
        self.nudges = {}
        segs = collections.defaultdict(list)          # layer -> [(rid, a, b, width, clearance, movable)]
        for rn in self.job.rnets:
            ok, path, _i0, _i1 = paths.get(rn.id, (0, [], 0, 0))
            if rn.is_pair or not ok or not path:
                continue
            for runs, _ in self.runs(path):
                for li, pts in runs:
                    v = _vertices(despike(list(pts)))
                    for i in range(len(v) - 1):
                        a, b = v[i], v[i + 1]
                        dx, dy = b[0] - a[0], b[1] - a[1]
                        if abs(abs(dx) - abs(dy)) > 1e-6 or abs(dx) < 1e-6:
                            continue
                        w, c = self.zone_rule(rn.cls, LineString([a, b]))
                        segs[self.L[li]].append((rn.id, a, b, w, c, 0 < i < len(v) - 2))
        moved = 0
        for layer, lst in segs.items():
            tree = STRtree([LineString([a, b]) for _, a, b, *_ in lst])

            def gap(i, j, shift=(0.0, 0.0)):
                """(missing clearance, unit vector from j to i) of parallel diagonals i and j, or None."""
                ri, a, b, w, c, _ = lst[i]
                rj, a2, b2, w2, c2, _ = lst[j]
                if ri == rj:
                    return None
                u = (b[0] - a[0], b[1] - a[1]); lu = math.hypot(*u); u = (u[0] / lu, u[1] / lu)
                u2 = (b2[0] - a2[0], b2[1] - a2[1]); l2 = math.hypot(*u2)
                if abs(u[0] * u2[1] - u[1] * u2[0]) / l2 > 1e-6:
                    return None                                   # not parallel
                n = (-u[1], u[0])
                d = (a[0] + shift[0] - a2[0]) * n[0] + (a[1] + shift[1] - a2[1]) * n[1]
                t0, t1 = sorted(((a2[0] - a[0]) * u[0] + (a2[1] - a[1]) * u[1], (b2[0] - a[0]) * u[0] + (b2[1] - a[1]) * u[1]))
                if min(t1, lu) - max(t0, 0.0) <= 1e-6:
                    return None                                   # not side by side
                need = (w + w2) / 2 + max(c, c2)
                sgn = 1.0 if d >= 0 else -1.0
                return need - abs(d), (n[0] * sgn, n[1] * sgn)

            for i in range(len(lst)):
                for j in tree.query(LineString([lst[i][1], lst[i][2]]).buffer(0.6)):
                    if j <= i:
                        continue
                    g = gap(i, j)
                    if g is None or not (1e-5 < g[0] < 0.006):
                        continue
                    delta = g[0] + 0.0008
                    for mv, other, dirn in ((i, j, g[1]), (j, i, (-g[1][0], -g[1][1]))):
                        key = (lst[mv][0], layer, _key(lst[mv][1]), _key(lst[mv][2]))
                        if not lst[mv][5] or key in self.nudges:
                            continue
                        sh = (dirn[0] * delta, dirn[1] * delta)
                        # the move must not bring it too close to a diagonal on its other side
                        if any((gg := gap(mv, k, sh)) is not None and gg[0] > 1e-5
                               for k in tree.query(LineString([lst[mv][1], lst[mv][2]]).buffer(0.6)) if k not in (mv, other)):
                            continue
                        self.nudges[key] = sh
                        moved += 1
                        break
                    else:
                        self.log("  warning: two diagonal tracks %.1f um under their clearance at (%.2f, %.2f) on %s could not be moved apart"
                                 % (g[0] * 1000, lst[i][1][0], lst[i][1][1], layer))
        if moved:
            self.log("  %d diagonal tracks moved sideways by a few microns (grid rounding next to a parallel diagonal)" % moved)

    def nudged(self, rid, layer, v):
        """Apply plan_nudges to the vertices of one run."""
        if not getattr(self, "nudges", None):
            return v
        v = list(v)
        for i in range(1, len(v) - 2):
            sh = self.nudges.get((rid, layer, _key(v[i]), _key(v[i + 1])))
            if sh is None:
                continue
            a, b = v[i], v[i + 1]
            out = []
            for pt, nb in ((a, v[i - 1]), (b, v[i + 2])):
                t = (pt[0] - nb[0], pt[1] - nb[1]); lt = math.hypot(*t); t = (t[0] / lt, t[1] / lt)
                delta = math.hypot(*sh); n = (sh[0] / delta, sh[1] / delta)
                k = n[0] * t[0] + n[1] * t[1]
                if abs(k) < 0.3:
                    out = None
                    break                                 # the neighbour runs (nearly) along the diagonal
                out.append((pt[0] + t[0] * delta / k, pt[1] + t[1] * delta / k))
            if out:
                v[i], v[i + 1] = out
        return v

    def into_pads(self, net, layer, pts):
        """A run whose end point stops just outside a pad of its net (its copper overlaps the pad)
        is led 0.1 mm into the pad. A run that ends just inside a through-hole pad of its net
        (closer to the edge than ``lead_depth``)
        is led on to the pad's centre, straight and inside the pad. KiCad did not connect a track
        that ended 0.05 mm inside a through-hole pad's edge (SMD
        pads are left alone: BGA lengths would change). Ends that are well inside are left alone, so
        lengths do not change where nothing is wrong."""
        if not hasattr(self, "_pads_of"):
            self._pads_of = {}
            for p in self.job.board.pads:
                self._pads_of.setdefault(p.net, []).append(p)
        for end in (0, -1):
            q = Point(pts[end])
            for p in self._pads_of.get(net, ()):
                if layer not in p.layers:
                    continue
                if not p.geom.contains(q):
                    # the end stops short of the pad (the copper overlaps it, the end point does not
                    # lie in it): KiCad then reports the pad unconnected. Lead on into the pad.
                    if p.geom.distance(q) > 0.2:
                        continue
                    c = (p.x, p.y)
                    seg = LineString([pts[end], c])
                    inside = seg.intersection(p.geom)
                    if inside.is_empty:
                        break
                    ins = [Point(x) for g_ in getattr(inside, "geoms", [inside]) for x in g_.coords]
                    first = min(ins, key=lambda r: r.distance(q))
                    depth = min(0.1, seg.length - first.distance(Point(pts[end])) )
                    t = (first.distance(Point(pts[end])) + max(depth, 0.0)) / max(seg.length, 1e-9)
                    tgt = seg.interpolate(min(t, 1.0), normalized=True).coords[0]
                    if end == 0:
                        pts.insert(0, tgt)
                    else:
                        pts.append(tgt)
                    break
                if p.smd:
                    continue
                if p.geom.exterior.distance(q) >= self.lead_depth:
                    break                  # well inside already
                c = (p.x, p.y)
                if math.dist(pts[end], c) < 1e-3 or not p.geom.buffer(1e-6).contains(LineString([pts[end], c])):
                    break
                # do not double back: only if the lead continues away from the run's last step
                nb = pts[1] if end == 0 else pts[-2]
                if math.dist(nb, c) < math.dist(nb, pts[end]):
                    break
                if end == 0:
                    pts.insert(0, c)
                else:
                    pts.append(c)
                break
        return pts

    def arc_ends_in_pads(self, prims, net, layer, lead=0.1):
        """KiCad 10 does not connect a pad to an arc that ends in it near its edge (the arc's end
        lies in the pad, the pad is still reported unconnected). A run that ends with an arc in a
        pad gets a short straight lead on, towards the pad's centre."""
        if not prims:
            return prims
        if not hasattr(self, "_pads_of"):
            self.into_pads(net, layer, [(0, 0), (0, 0)])
        def pad_at(pt):
            q = Point(pt)
            for p in self._pads_of.get(net, ()):
                if layer in p.layers and p.geom.contains(q):
                    return p
            return None
        out = list(prims)
        for first in (False, True):
            pr = out[0] if first else out[-1]
            if pr[0] == "L":
                continue
            end = pr[1] if first else pr[3]
            p = pad_at(end)
            if p is None:
                continue
            c = (p.x, p.y)
            d = math.dist(end, c)
            if d < 1e-3:
                continue
            k = min(lead, d) / d
            tip = (end[0] + (c[0] - end[0]) * k, end[1] + (c[1] - end[1]) * k)
            if not p.geom.buffer(1e-6).contains(LineString([end, tip])):
                continue
            seg = ("L", tip, end) if first else ("L", end, tip)
            if first:
                out.insert(0, seg)
            else:
                out.append(seg)
        return out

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
                # arcs are tested as polygons, their neighbours' arcs too: a few microns are lost
                # that way, so a fillet keeps 4 um in hand. Not for the single tracks of a pair
                # (stubs): P and N leave their gate at exactly the pair gap, and with the margin
                # one of the two was rounded and the other not, which brought them closer
                if self.clear(layer, g.buffer(w / 2, 16), owners, k, partner, partner_need, mycls=cls,
                              margin=0.0 if cls.pair else 0.004):
                    return r
                r *= 0.7
            return min(0.01, rgeo)   # tiny arc: within microns of the corner the router placed
        return G.round_polyline(pts, rfor)

    def to_tracks(self, prims, layer, net, cls, width=None):
        out = []
        for p in prims:
            g = LineString(G.prim_pts(p))
            w = width or self.zone_rule(cls, g)[0]
            if p[0] == "L" and not width and w < cls.width - 1e-9:
                # a line that only partly lies in a neck-down zone is split at the zone edge, so
                # it narrows only inside the zone (as the core assumed per cell)
                cuts = [0.0, 1.0]
                for zi, _ in cls.zones.items():
                    zg = self.zone_geoms.get(zi)
                    if zg is None or not zg.intersects(g):
                        continue
                    xb = zg.boundary.intersection(g)
                    for q in getattr(xb, "geoms", [xb]):
                        if q.geom_type == "Point":
                            cuts.append(g.project(q, normalized=True))
                        elif q.geom_type == "LineString" and q.length > 1e-6:
                            # the line runs along the zone's edge for a stretch: it is narrow
                            # there and no further (it stayed narrow to its far end before)
                            for xy_ in (q.coords[0], q.coords[-1]):
                                cuts.append(g.project(Point(xy_), normalized=True))
                cuts = sorted(set(round(c_, 9) for c_ in cuts))
                if len(cuts) > 2:
                    for t0, t1 in zip(cuts, cuts[1:]):
                        a_ = g.interpolate(t0, normalized=True).coords[0]
                        b_ = g.interpolate(t1, normalized=True).coords[0]
                        if math.dist(a_, b_) < 1e-6:
                            continue
                        seg = LineString([a_, b_])
                        out.append(Track(net, layer, self.zone_rule(cls, seg.interpolate(0.5, normalized=True))[0], a_, b_))
                    continue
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
        own = ("r", rn.owner)
        pieces = self.runs(path)
        if len(pieces) != 1:
            raise ValueError("pair %s: expected one path piece, got %d" % (rn.name, len(pieces)))
        runs, vpts = pieces[0]
        (p0, n0), (p1, n1) = rn.pads[0], rn.pads[-1]
        # extend the centreline from each launch point back to the pads' edge, along the normal
        # to the P-N axis: the offset tracks then arrive square to the pad pair and fan in
        runs = [list(r) for r in runs]
        stub0 = self.job.pair_escape.get(p0.ref) == "stubs"
        stub1 = self.job.pair_escape.get(p1.ref) == "stubs"
        split0 = stub0 or self.job.pair_escape.get(p0.ref) == "split"
        split1 = stub1 or self.job.pair_escape.get(p1.ref) == "split"
        if not split0:
            runs[0][1] = [_launch_q(p0, n0, runs[0][1][0])] + runs[0][1]
        if not split1:
            runs[-1][1] = runs[-1][1] + [_launch_q(p1, n1, runs[-1][1][-1])]
        # P side relative to the travel direction, taken at a coupled end (a split end takes either)
        first, last = runs[0][1], runs[-1][1]
        if not split0:
            u0 = self._dir(first, 0)
            s = 1 if _dot(G.left(u0), G.sub((p0.x, p0.y), first[0])) > 0 else -1
        elif not split1:
            ue = self._dir(last, -1)
            s = 1 if _dot(G.left(ue), G.sub((p1.x, p1.y), last[-1])) > 0 else -1
        else:
            # both ends free: the side that lets P and N reach their pads at the first end uncrossed
            # the side that gives the shorter and better matched stubs at both ends, by the reach
            # maps the gates were chosen from; without them, P on the side its pad is on
            u0 = self._dir(first, 0)
            s = 1 if _dot(G.left(u0), (p0.x - n0.x, p0.y - n0.y)) > 0 else -1
            maps = getattr(self.job, "reach_maps", {})
            if (rn.id, 0) in maps and (rn.id, 1) in maps and len(runs) >= 1:
                import numpy as _np

                def look(arr, li, pt, i0, j0):
                    ci, cj = self.g.ij(pt[0], pt[1])
                    a = arr[li, max(cj - j0 - 1, 0):cj - j0 + 2, max(ci - i0 - 1, 0):ci - i0 + 2]
                    return float(a.min()) if a.size else float("inf")
                best = None
                crossed = {1: [], -1: []}
                for cand in (1, -1):
                    tot, sk = 0.0, 0.0
                    for e, (li, pts) in ((0, runs[0]), (1, runs[-1])):
                        i0, j0, dP, dN = maps[(rn.id, e)]
                        u = self._dir(pts, 0 if e == 0 else -1)
                        at = pts[0] if e == 0 else pts[-1]
                        a = look(dP, li, G.add(at, G.left(u), cand * o), i0, j0)
                        b = look(dN, li, G.add(at, G.left(u), -cand * o), i0, j0)
                        tot += a + b
                        sk += a - b
                        # stubs that would have to cross (taken straight, as the core does): never,
                        # if the other side does without
                        pe, ne = rn.pads[0 if e == 0 else -1]
                        # the tracks behind the gate as they really run (the last 1.5 mm of the
                        # centreline, shifted to each side): a turn just before the gate counts
                        bk = list(pts) if e == 0 else list(reversed(pts))
                        body, run_ = [bk[0]], 0.0
                        for q_ in bk[1:]:
                            run_ += math.dist(body[-1], q_)
                            body.append(q_)
                            if run_ > 1.5:
                                break
                        pa, na = G.add(at, G.left(u), cand * o), G.add(at, G.left(u), -cand * o)
                        trk = {1: [(q_[0] + pa[0] - at[0], q_[1] + pa[1] - at[1]) for q_ in body],
                               -1: [(q_[0] + na[0] - at[0], q_[1] + na[1] - at[1]) for q_ in body]}
                        xs = _seg_cross(pa, (pe.x, pe.y), na, (ne.x, ne.y)) \
                            or any(_seg_cross(pa, (pe.x, pe.y), a_, b_) for a_, b_ in zip(trk[-1], trk[-1][1:])) \
                            or any(_seg_cross(na, (ne.x, ne.y), a_, b_) for a_, b_ in zip(trk[1], trk[1][1:]))
                        if xs or _fans_cross(pa, (pe.x, pe.y), na, (ne.x, ne.y), (-u[0], -u[1]) if e == 0 else u):
                            tot += 1e6
                            crossed[cand].append(at)
                    cost = tot + 2 * abs(sk)
                    if _np.isfinite(cost) and (best is None or cost < best[0]):
                        best = (cost, cand)
                if best is not None:
                    s = best[1]
                    # crossed on either side (the core judged the arrival before the ends were
                    # straightened): this arrival is withdrawn and the pair routed again
                    # crossed on either side: one stub has to change layer to get past the other. Noted;
                    # if the pair then comes out with a fault, that gate is not used again
                    for at_ in crossed[s]:
                        self.crossed_gates.append((rn.id, rn.name, at_))
        tracks, vias = [], []
        pv = cls.pair_via_pitch / 2
        # P and N on opposite sides at the two ends: the last via becomes a swap via
        swap_k = None
        nv = len(runs) - 1
        if nv > 0:
            lpts = runs[-1][1]
            ue = self._dir(lpts, -1)
            if not split1:
                s_end = 1 if _dot(G.left(ue), G.sub((p1.x, p1.y), lpts[-1])) > 0 else -1
                if s_end != s:
                    swap_k = nv - 1
            elif not split0:
                at = lpts[-1]
                Pq, Nq = G.add(at, G.left(ue), s * o), G.add(at, G.left(ue), -s * o)
                if _fans_cross(Pq, (p1.x, p1.y), Nq, (n1.x, n1.y), ue):     # as the core decided it
                    swap_k = nv - 1


        def flip(ri):
            return -1 if swap_k is not None and ri > swap_k else 1
        lb_ = cls.via_size / 2 + min(cls.gap, cls.clearance) + 0.01 + cls.width / 2
        ls_ = pv + max(lb_, o) * (math.sqrt(2) - 1) + (max(lb_, o) - o) + 0.02
        # centreline -> rounded primitives per run
        cprims = []
        vkeep = pv + cls.width
        for ri, (li, pts) in enumerate(runs):
            layer = self.L[li]
            pts = G.merge_collinear(pts)
            # grid jogs (a cell or two sideways) cannot take concentric arcs; drop them where the
            # straightened pair keeps its clearances. Ends at vias and coupled pads stay fixed.
            pts = self.dejog(pts, layer, cls, own, o,
                             fix0=not (ri == 0 and split0), fix1=not (ri == len(runs) - 1 and split1))
            if len(pts) < 2:
                pts = [pts[0], pts[0]]
            keep = (vkeep if ri > 0 else 0.0, vkeep if ri < len(runs) - 1 else 0.0)
            if swap_k is not None:
                keep = (ls_ if ri - 1 == swap_k else keep[0], ls_ if ri == swap_k else keep[1])
            if len(pts) > 2:   # pairs are always finished with concentric arcs (offsetting a sharp corner would kink)
                prims = self.round_centre(pts, layer, cls, own, o, keep)
            else:
                prims = [("L", a, b) for a, b in zip(pts, pts[1:]) if math.dist(a, b) > 1e-9]
            cprims.append((layer, pts, prims))
        # split ends: P and N each find their own way from the offset curve to their pad
        fans = {}
        for e, split in ((0, split0), (1, split1)):
            if not split:
                continue
            layer, pts, prims = cprims[0 if e == 0 else -1]
            u = self._dir(pts, 0 if e == 0 else -1)
            at = pts[0] if e == 0 else pts[-1]
            starts = {side: G.add(at, G.left(u), side * o) for side in (s, -s)}
            f_ = flip(0 if e == 0 else len(cprims) - 1)
            balls = {s * f_: (rn.pads[0 if e == 0 else -1][0]), -s * f_: (rn.pads[0 if e == 0 else -1][1])}
            back = u if e == 0 else (-u[0], -u[1])         # from the end point into the pair's body
            if (stub0 if e == 0 else stub1):
                # trunk + stubs: the coupled part ends here (the gate); the stubs are routed later
                # both tracks run on straight for three cells: the stub of each starts on this lead
                # (one cell before its end, so its first corner can be rounded), and the other
                # stub, routed on the grid, sees the lead as the fixed copper it is. Without the
                # lead in the trunk, a stub turning in front of the other's first steps came 5 to
                # 15 um too close. (A stub starting at the lead's end with its own cell of lead
                # was tried: the faults came back.)
                res_ = self.g.res
                outd = (-back[0], -back[1])
                zc_ = self.zone_rule(cls, Point(starts[s]))[1]
                nl_ = 0                                   # cells of lead that keep their clearances
                for k_ in (3, 2):
                    if all(self.clear(layer, LineString([starts[sd], G.add(starts[sd], outd, k_ * res_)]).buffer(cls.width / 2, 8),
                                      {own}, zc_, mycls=cls) for sd in starts):
                        nl_ = k_
                        break
                if nl_:
                    lead = {sd: G.add(starts[sd], outd, nl_ * res_) for sd in starts}
                    fans[e] = {sd: ([lead[sd], starts[sd]] if e == 0 else [starts[sd], lead[sd]]) for sd in starts}
                else:                                     # no room: the stubs bring their own lead, as before 0.4
                    fans[e] = {sd: [starts[sd]] for sd in starts}
                self.gates.append((rn, e, layer, {balls[sd].net: G.add(starts[sd], outd, max(nl_ - 1, 0) * res_) for sd in starts},
                                   outd, {balls[sd].net: balls[sd] for sd in starts}, 1 if nl_ else 2, at))
                continue
            fan = self.split_fan(layer, cls, own, starts, balls, rn.name, back,
                                 has_via=bool(imp0 if e == 0 else imp1))
            fans[e] = {sd: (list(reversed(pl)) if e == 0 else pl) for sd, pl in fan.items()}
        # where each net's vias go (the partner's are obstacles for this track's fillets)
        via_at = {P: [], Nn: []}
        for k in range(len(cprims) - 1):
            uk = self._dir(cprims[k][1], -1)
            if k == swap_k:
                via_at[P].append(G.add(vpts[k], uk, pv))
                via_at[Nn].append(G.add(vpts[k], uk, -pv))
            else:
                via_at[P].append(G.add(vpts[k], G.left(uk), s * flip(k) * pv))
                via_at[Nn].append(G.add(vpts[k], G.left(uk), -s * flip(k) * pv))
        for pads_, imp in (((p0, n0), imp0), ((p1, n1), imp1)):
            if imp:
                via_at[P].append((pads_[0].x, pads_[0].y))
                via_at[Nn].append((pads_[1].x, pads_[1].y))
        # build P/N track paths run by run: stub/jog points + offset curve
        for side, net, pads in ((s, P, (p0, p1)), (-s, Nn, (n0, n1))):
            other = Nn if net == P else P
            avoid = [Point(q).buffer(cls.via_size / 2, 16) for q in via_at[other]]
            for ri, (layer, pts, prims) in enumerate(cprims):
                ps = side * flip(ri)                      # this track's side in this run
                d = ps * o
                uin = self._dir(pts, 0)
                uout = self._dir(pts, -1)
                # where this run starts / ends for this track
                if ri == 0:
                    a = (pads[0].x, pads[0].y)
                    head = None
                elif ri - 1 == swap_k:
                    # leaving a swap via: the track from the rear via passes the front one
                    ul = self._dir(cprims[ri - 1][1], -1)
                    head, prims, pts = self.swap_leg(vpts[ri - 1], ul, ps, side == s, prims, pts, o, pv, cls, out=True)
                    a = head[0]
                else:
                    vin = vpts[ri - 1]
                    ul = self._dir(cprims[ri - 1][1], -1)
                    a = G.add(vin, G.left(ul), ps * pv)
                    head = None
                if ri == len(cprims) - 1:
                    b = (pads[1].x, pads[1].y)
                    tail = None
                elif ri == swap_k:
                    tail, prims, pts = self.swap_leg(vpts[ri], uout, ps, side == s, prims, pts, o, pv, cls, out=False)
                    b = tail[-1]
                else:
                    a_v = vpts[ri]
                    b = G.add(a_v, G.left(uout), ps * pv)
                    tail = None
                body = [G.offset_prim(p, d) for p in prims] if prims else []
                start_off = G.add(pts[0], G.left(uin), d)
                end_off = G.add(pts[-1], G.left(uout), d)
                if head is None:
                    head = [a, start_off] if math.dist(a, start_off) > 1e-6 else []
                else:
                    head = head + [start_off]
                if tail is None:
                    tail = [end_off, b] if math.dist(end_off, b) > 1e-6 else []
                else:
                    tail = [end_off] + tail
                if ri == 0 and 0 in fans:
                    head = fans[0][ps]
                if ri == len(cprims) - 1 and 1 in fans:
                    tail = fans[1][ps]
                prims_t = self.join_stubs(head, body, tail, layer, cls, own, net, side, avoid=avoid)
                tracks += self.to_tracks(prims_t, layer, net, cls, width=cls.width)
                if ri < len(cprims) - 1:
                    vias.append(Via(net, b[0], b[1], cls.via_size, cls.via_drill))
            # implicit via-in-pad at the ends
            if imp0:
                vias.append(Via(net, pads[0].x, pads[0].y, cls.via_size, cls.via_drill))
            if imp1:
                vias.append(Via(net, pads[1].x, pads[1].y, cls.via_size, cls.via_drill))
        # defects of the finished copper that the core's centreline model does not see: P against N
        # (a turn too tight for the offset tracks) and track against static copper next to vias
        from shapely.ops import unary_union as _uu
        for ly in {t.layer for t in tracks}:
            tp = [t for t in tracks if t.layer == ly and t.net == P and t.length() > 1e-6]
            tn = [t for t in tracks if t.layer == ly and t.net == Nn and t.length() > 1e-6]
            if tp and tn:
                gn = _uu([t.geom().buffer(t.width / 2, 8) for t in tn])
                for t in tp:
                    gt = t.geom().buffer(t.width / 2, 8)
                    zc_ = self.zone_rule(cls, gt)[1]
                    need = (zc_ if zc_ < cls.clearance else cls.gap) - 0.006
                    if gt.distance(gn) < need:
                        c_ = gt.centroid
                        self.pair_defects.append((rn.id, rn.name, c_.x, c_.y, "P to N"))
                        break
            for t in tp + tn:
                gt = t.geom().buffer(t.width / 2, 8)
                zc_ = self.zone_rule(cls, gt)[1]
                bad = False
                for (l2, g2, own2, oc, kind) in self.ix.near(ly, gt, pad=0.6):
                    if own2 == own or own2[0] == "r":
                        continue
                    need = self.edge_clr if kind == "edge" else (self.job.hole_copper if kind == "hole" else max(zc_, oc))
                    if gt.distance(g2) < need - 0.006:
                        bad = True
                        break
                if bad:
                    c_ = gt.centroid
                    self.pair_defects.append((rn.id, rn.name, c_.x, c_.y, "to fixed copper"))
                    break
        # a split end whose fans left too much skew is withdrawn like one without a fan
        lp = sum(t.length() for t in tracks if t.net == P)
        ln = sum(t.length() for t in tracks if t.net == Nn)
        if fans and not (stub0 or stub1) and abs(lp - ln) > self.job.pair_skew_max + 0.3:
            e = 1 if 1 in fans else 0
            pts_e = cprims[-1][1] if e == 1 else cprims[0][1]
            at = pts_e[-1] if e == 1 else pts_e[0]
            if not any(n_ == rn.name for n_, _ in self.fan_failures):
                self.log("  pair %s: P/N skew %.2f mm from its split end; trying another arrival" % (rn.name, lp - ln))
                self.fan_failures.append((rn.name, at))
        return tracks, vias

    def swap_leg(self, v, u, ps, is_p, prims, pts, o, pv, cls, out):
        """Geometry at a swap via (two vias on the centreline, one behind the other).
        Arriving (out=False): P runs to the front via, passing the rear one on its side;
        N drops into the rear via. Leaving (out=True): N leaves the rear via, passing the front
        one on its (new) side; P leaves the front via. The centreline body is shortened by the
        swap via's length. Returns (stub points without the body end, prims, pts)."""
        # P to N: the checker asks for the pair gap (less 5 um) outside zones
        lb = cls.via_size / 2 + min(cls.gap, cls.clearance) + 0.01 + cls.width / 2
        lb = max(lb, o)
        tt = lb * (math.sqrt(2) - 1)                   # the 45-degree run-up clears the via at lb
        ls = pv + tt + (lb - o) + 0.02                 # straight length the swap needs on each side
        rear, front = G.add(v, u, -pv), G.add(v, u, pv)
        L_ = G.left(u)
        # cut the body back from the via by ls (the core keeps the run into a via straight)
        if out:
            cut = G.add(v, u, ls)
            prims, pts = _trim_start(prims, pts, cut)
        else:
            cut = G.add(v, u, -ls)
            prims, pts = _trim_end(prims, pts, cut)
        if not out:
            if is_p:            # arriving P: around the rear via to the front one
                return [G.add(G.add(rear, L_, ps * lb), u, -tt), G.add(v, L_, ps * lb), front], prims, pts
            # N keeps its line a little longer, so the two tracks have parted before it turns in
            return [G.add(G.add(v, u, -ls + 0.15), L_, ps * o), rear], prims, pts
        # leaving: N comes from the rear via round the front one, P from the front via
        if not is_p:
            return [rear, G.add(v, L_, ps * lb), G.add(G.add(front, L_, ps * lb), u, tt)], prims, pts
        return [front, G.add(G.add(v, u, ls - 0.15), L_, ps * o)], prims, pts

    def split_fan(self, layer, cls, own, starts, pads, name, back, res=0.025, has_via=False):
        """Route the two tracks of a split pair end on ``layer``: from each offset start point
        to its own pad centre, around the other track's pad (and via) where needed.
        Returns {side: polyline start -> pad}. Falls back to straight lines if no legal way."""
        import heapq
        import numpy as np
        import shapely
        pts_all = list(starts.values()) + [(p.x, p.y) for p in pads.values()]
        x0 = min(q[0] for q in pts_all) - 1.0
        y0 = min(q[1] for q in pts_all) - 1.0
        x1 = max(q[0] for q in pts_all) + 1.0
        y1 = max(q[1] for q in pts_all) + 1.0
        nx_, ny_ = int((x1 - x0) / res) + 1, int((y1 - y0) / res) + 1
        X, Y = np.meshgrid(x0 + np.arange(nx_) * res, y0 + np.arange(ny_) * res)
        P = shapely.points(X.ravel(), Y.ravel())
        hw = cls.width / 2
        box = shapely.box(x0, y0, x1, y1)
        _, zc = self.zone_rule(cls, box)
        # distance each cell centre may come to other copper: need + half width
        base = np.ones(P.shape, bool)
        for (ly, g, ow, oc, kind) in self.ix.near(layer, box, pad=0.6):
            if ow == own:
                continue
            need = self.edge_clr if kind == "edge" else (self.job.hole_copper if kind == "hole" else max(zc, oc))
            base &= shapely.distance(P, g) >= need + hw - 1e-4
        # the pair's own pads and their vias-in-pad belong to one net each
        pad_cu = {}
        for sd, pd in pads.items():
            g = pd.geom
            if has_via:            # the pair changes layer in these pads (vias in the pads)
                g = g.union(Point(pd.x, pd.y).buffer(cls.via_size / 2, 16))
            pad_cu[sd] = g
        # inside a neck-down zone the two tracks run apart like any two nets there: the zone's
        # clearance; elsewhere they keep the pair gap
        gap_need = zc if zc < cls.clearance else max(zc, cls.gap if getattr(cls, "gap", None) else zc)

        def idx(q):
            return int(round((q[1] - y0) / res)), int(round((q[0] - x0) / res))

        def route(sd, extra):
            ok = base.copy()
            partner_body = LineString([starts[-sd], G.add(starts[-sd], back, 1.5)]).buffer(hw, 8)
            for g in [pad_cu[-sd], partner_body] + extra:
                ok &= shapely.distance(P, g) >= gap_need + hw - 1e-4
            ok = ok.reshape(ny_, nx_)
            a, b = idx(starts[sd]), idx((pads[sd].x, pads[sd].y))
            # the track may leave its start point and enter its own pad regardless of the mask
            for (cj, ci) in (a, b):
                ok[max(cj - 1, 0):cj + 2, max(ci - 1, 0):ci + 2] = True
            inpad = shapely.contains(pad_cu[sd], P).reshape(ny_, nx_)
            ok |= inpad
            D8 = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
            dist = {a: 0.0}
            par = {a: None}
            h = [(0.0, a)]
            while h:
                f, c = heapq.heappop(h)
                if c == b:
                    break
                gc = dist[c]
                if f > gc + math.hypot(c[0] - b[0], c[1] - b[1]) + 1e-9:
                    continue
                for dj, di in D8:
                    q = (c[0] + dj, c[1] + di)
                    if not (0 <= q[0] < ny_ and 0 <= q[1] < nx_) or not ok[q]:
                        continue
                    if dj and di and not (ok[c[0] + dj, c[1]] and ok[c[0], c[1] + di]):
                        continue
                    ng = gc + (1.41421356 if dj and di else 1.0)
                    if par.get(c) is not None and (q[0] - c[0], q[1] - c[1]) != (c[0] - par[c][0], c[1] - par[c][1]):
                        ng += 0.6            # prefer few corners
                    if ng < dist.get(q, 1e30):
                        dist[q] = ng
                        par[q] = c
                        heapq.heappush(h, (ng + math.hypot(q[0] - b[0], q[1] - b[1]), q))
            if b not in par:
                return None
            cells = []
            c = b
            while c is not None:
                cells.append(c)
                c = par[c]
            cells.reverse()
            # string-pull on the mask (line of sight between kept points)
            def los(u, v):
                n = int(max(abs(u[0] - v[0]), abs(u[1] - v[1])) * 2) + 1
                for k in range(n + 1):
                    t = k / n
                    jj, ii = int(round(u[0] + (v[0] - u[0]) * t)), int(round(u[1] + (v[1] - u[1]) * t))
                    if not ok[jj, ii]:
                        return False
                return True
            out = [cells[0]]
            i = 0
            while i < len(cells) - 1:
                j = len(cells) - 1
                while j > i + 1 and not los(cells[i], cells[j]):
                    j -= 1
                out.append(cells[j])
                i = j
            pl = [starts[sd]] + [(x0 + c[1] * res, y0 + c[0] * res) for c in out[1:-1]] + [(pads[sd].x, pads[sd].y)]
            return G.merge_collinear(pl)

        def length(pl):
            return sum(math.dist(a, b) for a, b in zip(pl, pl[1:]))

        best = None
        sides = list(starts.keys())
        for first in sides:
            second = -first
            r1 = route(first, [])
            if r1 is None:
                continue
            r2 = route(second, [LineString(r1).buffer(hw, 8)])
            if r2 is None:
                continue
            tot = length(r1) + length(r2)
            if best is None or tot < best[0]:
                best = (tot, {first: r1, second: r2})
        if best is None:
            mid_ = tuple((a + b) / 2 for a, b in zip(*starts.values()))
            self.fan_failures.append((name, mid_))
            self.log("  warning: pair %s: no legal split escape on %s; straight stubs used" % (name, layer))
            return {sd: [starts[sd], (pads[sd].x, pads[sd].y)] for sd in starts}
        return best[1]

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

    def pair_seg_clear(self, layer, cls, own, o, a, b):
        if math.dist(a, b) < 1e-9:
            return True
        u = G.unit(G.sub(b, a))
        for d in (o, -o):
            g = LineString([G.add(a, G.left(u), d), G.add(b, G.left(u), d)]).buffer(cls.width / 2, 8)
            if not self.clear(layer, g, {own}, self.zone_rule(cls, g)[1], mycls=cls):
                return False
        return True

    def dejog(self, pts, layer, cls, own, o, fix0=True, fix1=True, short=0.3):
        pts = list(pts)
        changed = True
        while changed and len(pts) > 2:
            changed = False
            # shortest legs first
            order = sorted(range(1, len(pts) - 1),
                           key=lambda i: min(math.dist(pts[i - 1], pts[i]), math.dist(pts[i], pts[i + 1])))
            for i in order:
                if min(math.dist(pts[i - 1], pts[i]), math.dist(pts[i], pts[i + 1])) >= short:
                    break
                if (fix0 and i == 1) or (fix1 and i == len(pts) - 2):
                    continue
                # no new turn sharper than 90 degrees at the neighbours
                nd = G.sub(pts[i + 1], pts[i - 1])
                if i >= 2 and _dot(G.sub(pts[i - 1], pts[i - 2]), nd) < -1e-9:
                    continue
                if i + 2 < len(pts) and _dot(nd, G.sub(pts[i + 2], pts[i + 1])) < -1e-9:
                    continue
                if self.pair_seg_clear(layer, cls, own, o, pts[i - 1], pts[i + 1]):
                    pts = G.merge_collinear(pts[:i] + pts[i + 1:])
                    changed = True
                    break
            if not changed and not fix1 and len(pts) > 2 and math.dist(pts[-2], pts[-1]) < short:
                pts = pts[:-1]          # a split end may simply end earlier: the fan takes over
                changed = True
            if not changed and not fix0 and len(pts) > 2 and math.dist(pts[0], pts[1]) < short:
                pts = pts[1:]
                changed = True
        return pts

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

    def join_stubs(self, head, body, tail, layer, cls, own, net, side, avoid=()):
        """Concatenate stub polylines with the offset body and fillet the joints per track."""
        partner = None   # partner shares the owner; checked by the pair construction itself
        # expand into a primitive list, then fillet consecutive line/line joints
        prims = []
        for a_, b_ in zip(head, head[1:]):
            if math.dist(a_, b_) > 1e-7:
                prims.append(("L", a_, b_))
        prims += body
        for a_, b_ in zip(tail, tail[1:]):
            if math.dist(a_, b_) > 1e-7:
                prims.append(("L", a_, b_))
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
                        zc_ = self.zone_rule(cls, g)[1]
                        if self.clear(layer, g, {own}, zc_, mycls=cls) and \
                                all(g.distance(av) >= zc_ - 1e-4 for av in avoid):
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
        self.plan_nudges(paths)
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
                    self.ix.add(self.L[li], g, ("r", rn.owner), self.zone_rule(rn.cls, g)[1])
                for v in vpts:
                    vr = rn.cls.pair_via_pitch / 2 + rn.cls.via_size / 2 if rn.is_pair else rn.cls.via_size / 2
                    for ly in self.job.board.copper:
                        self.ix.add(ly, Point(v).buffer(vr, 16), ("r", rn.owner), rn.cls.clearance, "via")
                        self.ix.add(ly, Point(v).buffer(vr - rn.cls.via_size / 2 + rn.cls.via_drill / 2, 16), ("r", rn.owner), 0.0, "hole")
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
                kts, kvs = getattr(self.job, "kept", {}).get(rn.nets[0], ([], [])) if rn.gate is None else ([], [])
                t, v = t + list(kts), v + list(kvs)
            own = ("r", rn.owner)
            self.ix.remove_owner(own)
            for tr in t:
                self.ix.add(tr.layer, tr.geom().buffer(tr.width / 2, 16), own, self.zone_rule(rn.cls, tr.geom())[1])
            for vv in v:
                for ly in self.job.board.copper:
                    self.ix.add(ly, Point(vv.x, vv.y).buffer(vv.size / 2, 16), own, rn.cls.clearance, "via")
                    self.ix.add(ly, Point(vv.x, vv.y).buffer(vv.drill / 2, 16), own, 0.0, "hole")
            tracks += t
            vias += v
            lens = {n: sum(tr.length() for tr in t if tr.net == n) for n in rn.nets}
            info[rn.id] = dict(ok=True, lengths=lens, vias=sum(1 for vv in v if vv.net == rn.nets[0]),
                               length=sum(lens.values()) / len(lens))
        return tracks, vias, info


def _key(pt):
    return (round(pt[0], 4), round(pt[1], 4))


def _vertices(pts):
    """The corner points of a polyline (points in the middle of a straight stretch dropped)."""
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = out[-1], pts[i], pts[i + 1]
        if abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) > 1e-9 or \
                (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) < 0:
            out.append(b)
    if len(pts) > 1:
        out.append(pts[-1])
    return out


def despike(pts):
    """Drop points where a run turns straight back on itself (a spike of a cell or two that
    smoothing can leave; it is drawn as a 180 degree corner)."""
    out = list(pts)
    changed = True
    while changed and len(out) > 2:
        changed = False
        for i in range(1, len(out) - 1):
            a, b, c = out[i - 1], out[i], out[i + 1]
            u = (b[0] - a[0], b[1] - a[1]); v = (c[0] - b[0], c[1] - b[1])
            lu, lv = math.hypot(*u), math.hypot(*v)
            if lu < 1e-9 or lv < 1e-9:
                del out[i]; changed = True; break
            if (u[0] * v[0] + u[1] * v[1]) / (lu * lv) < -0.95:      # turns back by more than ~160 deg
                del out[i]; changed = True; break
    return out


def _seg_cross(a, b, c, d):
    d1 = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d2 = (b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0])
    d3 = (d[0] - c[0]) * (a[1] - c[1]) - (d[1] - c[1]) * (a[0] - c[0])
    d4 = (d[0] - c[0]) * (b[1] - c[1]) - (d[1] - c[1]) * (b[0] - c[0])
    return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))


def _fans_cross(p, q, n, m, u, L=1.5):
    """Straight fans p->q and n->m arriving along u: crossing each other or the other's track."""
    return (_seg_cross(p, q, n, m) or _seg_cross(p, q, G.add(n, u, -L), n)
            or _seg_cross(n, m, G.add(p, u, -L), p))


def _trim_end(prims, pts, cut):
    """Shorten a run whose last primitive is a straight line ending at the via so it ends at
    ``cut`` (on that line)."""
    if prims and prims[-1][0] == "L":
        a = prims[-1][1]
        prims = prims[:-1] + [("L", a, cut)] if math.dist(a, cut) > 1e-6 else prims[:-1]
    pts = pts[:-1] + [cut]
    return prims, pts


def _trim_start(prims, pts, cut):
    if prims and prims[0][0] == "L":
        b = prims[0][2]
        prims = [("L", cut, b)] + prims[1:] if math.dist(cut, b) > 1e-6 else prims[1:]
    pts = [cut] + pts[1:]
    return prims, pts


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
