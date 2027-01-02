"""Signal-integrity checks on a routed board: delay, crosstalk, return paths.

Configured by the job's ``[si]`` section (see docs/job-format.md):

    [si]
    planes = ["In1.Cu", "In2.Cu", "In4.Cu"]   # reference planes (default: auto from zones)
    rise_time_ps = 300                         # 20-80 % edge rate used for crosstalk
    driver_ohm = 40                            # driver output impedance (NEXT reflection)
    xtalk_max = 0.05                           # budget per victim, fraction of the swing
    same_driver = [['^/A[0-9]+$', '^/CS_N$']]     # sets of nets always driven from the same end (see below)
    stitch_distance = 1.0                      # mm: return via / decoupling distance at layer changes
    pin_delays = { U1 = "u1_pkg_delays.csv" }

Delay: each track contributes its length times the field-solved delay per mm
for its layer and width; vias add their barrel delay between the layers they
join; package delays add per pin.

Crosstalk at the victim's receiver, per aggressor and summed (an upper bound):

* FEXT = |kf| * coupled length / rise time;
* NEXT = kb * min(1, coupled length / L_sat), L_sat = t_rise / (2 t_d);
  - between members of the same length group (driven from the same end at the
    same time, e.g. a DDR byte) NEXT travels back to the victim's driver and
    only the reflected part (|Γ| of the driver) reaches the receiver;
  - the same holds for nets named together in ``same_driver`` (an address and
    control bus: always driven by the controller);
  - between other nets (independent timing or opposite direction) the whole
    NEXT counts.

Return paths: every track should have its reference plane's copper under it
(band of track width + 2 h each side) and every layer change that changes
reference plane needs a nearby via of the plane's net (same net on both
planes) or a decoupling capacitor between the two planes' nets.
"""

import collections
import csv
import math
import os

import numpy as np
import shapely
from shapely.geometry import LineString, Point
from shapely.ops import unary_union
from shapely.strtree import STRtree

from .fieldsolve import Lines, Stackup
from .sexpr import find, get


class SI:
    def __init__(self, job, board):
        self.job, self.b = job, board
        cfg = job.raw.get("si", {})
        self.cfg = cfg
        planes = cfg.get("planes")
        if planes is None:
            planes = auto_planes(board, job.layers)
        self.stack = Stackup.from_board(board.tree, planes)
        self.lines = Lines(self.stack)
        self.tr = float(cfg.get("rise_time_ps", 300))
        self.rd = float(cfg.get("driver_ohm", 40))
        self.xmax = float(cfg.get("xtalk_max", 0.05))
        self.stitch_d = float(cfg.get("stitch_distance", 1.0))
        self.cap_d = float(cfg.get("cap_distance", 3 * self.stitch_d))
        self.via_ps = cfg.get("via_delay_ps")          # None: from geometry
        self.pin_delay = {}
        for ref, fn in cfg.get("pin_delays", {}).items():
            path = fn if os.path.isabs(fn) else os.path.join(job.dir, fn)
            for pin, d in read_pin_delays(path).items():
                self.pin_delay[(ref, pin)] = d
        self.plane_net = plane_nets(board, self.stack.planes)

    # ---------------------------------------------------------------- delay
    def pps(self, layer, w):
        return self.lines.delay(layer, w)

    def via_delay(self, v):
        if self.via_ps is not None:
            return float(self.via_ps)
        return self.lines.via_delay(v.layers[0], v.layers[-1]) * 0.6   # signal uses part of the barrel

    def net_delay(self, net, tracks, vias, pads):
        d = sum(t.length() * self.pps(t.layer, t.width) for t in tracks)
        d += self._via_part(net, tracks, vias)
        d += sum(self.pin_delay.get((p.ref, p.number), 0.0) for p in pads)
        return d

    def _via_part(self, net, tracks, vias):
        tot = 0.0
        for v in vias:
            lys = {t.layer for t in tracks if (math.dist(t.a, (v.x, v.y)) < 1e-3 or math.dist(t.b, (v.x, v.y)) < 1e-3)}
            if len(lys) >= 2:
                cu = [l for l in self.b.copper if l in lys]
                tot += self.lines.via_delay(cu[0], cu[-1]) if self.via_ps is None else float(self.via_ps)
            else:
                tot += self.via_delay(v)
        return tot

    # ---------------------------------------------------------------- crosstalk
    def coupling_table(self, layer, w, gaps=None):
        gaps = gaps or [0.08, 0.1, 0.125, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.7, 1.0]
        kb, kf = [], []
        for g in gaps:
            p = self.lines.pair(layer, w, g)
            kb.append(p["kb"])
            kf.append(abs(p["kf_ps_per_mm"]))
        return np.array(gaps), np.array(kb), np.array(kf)

    def crosstalk(self, victims, group_of, max_gap=1.0, partner=None):
        """Per victim net: dict(total, fext, next, worst aggressors)."""
        b = self.b
        gam = abs((self.rd - 50.0) / (self.rd + 50.0))
        bylayer = collections.defaultdict(list)
        for t in b.tracks:
            if not t.is_arc and math.dist(t.a, t.b) > 0.05:
                bylayer[t.layer].append(t)
        tables = {}
        out = {}
        for ly, ts in bylayer.items():
            geoms = [LineString([t.a, t.b]) for t in ts]
            tree = STRtree(geoms)
            for i, t in enumerate(ts):
                if t.net not in victims:
                    continue
                key = (ly, round(t.width, 4))
                if key not in tables:
                    tables[key] = self.coupling_table(ly, t.width)
                gaps, kbs, kfs = tables[key]
                td = self.pps(ly, t.width)
                lsat = self.tr / (2 * td)
                for j in tree.query(geoms[i].buffer(max_gap + 0.3)):
                    a = ts[j]
                    if a.net == t.net or not a.net or (partner and partner.get(t.net) == a.net):
                        continue
                    L, g = parallel(t, a)
                    if L <= 0 or g > max_gap:
                        continue
                    kb = float(np.interp(g, gaps, kbs))
                    kf = float(np.interp(g, gaps, kfs))
                    rec = out.setdefault(t.net, collections.defaultdict(lambda: [0.0, 0.0, 0.0]))
                    r = rec[a.net]
                    r[0] += L
                    r[1] += kf * L / self.tr
                    ga, gb = group_of.get(t.net), group_of.get(a.net)
                    if isinstance(ga, (set, frozenset)) or isinstance(gb, (set, frozenset)):
                        same = bool(ga and gb and set(ga) & set(gb))
                    else:
                        same = ga is not None and ga == gb
                    nxt = kb * min(1.0, L / lsat)
                    r[2] = max(r[2], nxt * (gam if same else 1.0))   # NEXT saturates: take the worst run
        res = {}
        for v, aggs in out.items():
            fext = sum(x[1] for x in aggs.values())
            nxt = sum(x[2] for x in aggs.values())
            worst = sorted(aggs.items(), key=lambda kv: -(kv[1][1] + kv[1][2]))[:3]
            res[v] = dict(total=fext + nxt, fext=fext, next=nxt,
                          worst=[(n, x[0], x[1] + x[2]) for n, x in worst])
        return res

    # ---------------------------------------------------------------- return paths
    def plane_copper(self):
        """Filled copper per plane layer: {layer: (net, geometry)} from zone fills in the file."""
        out = {}
        for z in find(self.b.tree, "zone"):
            lys = get(z, "layers") or get(z, "layer")
            if lys is None:
                continue
            net = self.b.net_of(z)
            for fp in find(z, "filled_polygon"):
                ly = str((get(fp, "layer") or [None, lys[1]])[1])
                if ly not in self.stack.planes:
                    continue
                xy = [(float(q[1]), float(q[2])) for q in find(get(fp, "pts"), "xy")]
                if len(xy) >= 3:
                    out.setdefault(ly, collections.defaultdict(list))[net].append(shapely.Polygon(xy).buffer(0))
        return {ly: {n: unary_union(gs) for n, gs in d.items()} for ly, d in out.items()}

    def return_paths(self, nets):
        """Return-path report, or (None, None) without zone fills.

        Per track: its band (track + 2 h each side) on the reference plane must be copper of one
        plane net. ``uncovered``: band over no copper (voids, antipads, plane edge); ``splits``: band
        over two different plane nets (crossing a split). ``changes``: layer changes whose two
        reference planes have no nearby return path (stitching via of the common net, or a
        decoupling capacitor between the two nets)."""
        cu = self.plane_copper()
        if not cu:
            return None, None
        planes = {ly: unary_union(list(d.values())) for ly, d in cu.items()}
        uncovered = collections.defaultdict(float)
        splits = collections.defaultdict(float)
        details = []
        for t in self.b.tracks:
            if t.net not in nets:
                continue
            ref = self.stack.ref_plane(t.layer)
            if ref is None:
                continue
            h = self.stack.height(t.layer)
            band = t.geom().buffer(t.width / 2 + 2 * h, 8)
            L = t.length()
            if ref not in planes:
                uncovered[t.net] += L
                continue
            miss = band.difference(planes[ref]).area / max(band.area, 1e-9)
            hits = [n for n, g in cu[ref].items() if g.intersection(band).area > 0.02 * band.area]
            if len(hits) > 1:
                splits[t.net] += L
                c = band.centroid
                details.append(("split", t.net, t.layer, ref, "/".join(hits), L, c.x, c.y))
            elif miss > 0.02:
                uncovered[t.net] += miss * L
                if miss * L > 0.3:
                    c = band.difference(planes[ref]).centroid
                    details.append(("void", t.net, t.layer, ref, "", miss * L, c.x, c.y))
        vias_by_net = collections.defaultdict(list)
        for v in self.b.vias:
            vias_by_net[v.net].append(v)
        caps = self._decaps()
        bad = []
        for net in nets:
            for v in vias_by_net.get(net, []):
                lys = sorted({t.layer for t in self.b.tracks if t.net == net and
                              (math.dist(t.a, (v.x, v.y)) < 1e-3 or math.dist(t.b, (v.x, v.y)) < 1e-3)},
                             key=self.b.copper.index)
                if len(lys) < 2:
                    continue
                refs = [self.stack.ref_plane(l) for l in (lys[0], lys[-1])]
                if None in refs or refs[0] == refs[1]:
                    continue
                n0 = self._net_near(cu, refs[0], v.x, v.y)
                n1 = self._net_near(cu, refs[1], v.x, v.y)
                kind = ("via", n0) if (n0 and n0 == n1) else (("cap", tuple(sorted((n0, n1)))) if (n0 and n1) else ("none", None))
                if n0 and n0 == n1:
                    ok = any(math.hypot(w.x - v.x, w.y - v.y) <= self.stitch_d for w in vias_by_net.get(n0, [])) or \
                         any(math.hypot(p.x - v.x, p.y - v.y) <= self.stitch_d and p.drill > 0 for p in self.b.pads if p.net == n0)
                    need = "%s via within %.1f mm" % (n0, self.stitch_d)
                elif n0 and n1:
                    ok = any(math.hypot(c[0] - v.x, c[1] - v.y) <= self.cap_d for c in caps.get(frozenset((n0, n1)), []))
                    need = "%s and %s capacitor within %.1f mm" % (n0, n1, self.cap_d)
                else:
                    ok, need = False, "plane copper on %s and %s at the via" % tuple(refs)
                if not ok:
                    bad.append((net, v.x, v.y, "%s->%s" % (lys[0], lys[-1]), need, kind))
        return dict(uncovered=dict(uncovered), splits=dict(splits), details=details), bad

    @staticmethod
    def _net_near(cu, layer, x, y, r=0.8):
        p = Point(x, y)
        best, bd = None, r
        for n, g in cu.get(layer, {}).items():
            d = g.distance(p)
            if d < bd:
                best, bd = n, d
        return best

    def _decaps(self):
        """Two-pad parts whose pads sit on two different plane nets: {frozenset(nets): [(x, y)]}."""
        pn = set()
        for d in self.plane_net.values():
            pn |= set(d)
        out = collections.defaultdict(list)
        for fp in self.b.footprints:
            if len(fp.pads) != 2:
                continue
            a, c = fp.pads[0].net, fp.pads[1].net
            if a != c and a in pn and c in pn:
                out[frozenset((a, c))].append((fp.x, fp.y))
        return out


def parallel(t, a, tol_deg=3.0):
    """Coupled length and edge gap of two straight tracks running side by side."""
    u = (t.b[0] - t.a[0], t.b[1] - t.a[1])
    lu = math.hypot(*u)
    v = (a.b[0] - a.a[0], a.b[1] - a.a[1])
    lv = math.hypot(*v)
    if lu < 1e-9 or lv < 1e-9:
        return 0.0, 1e9
    cosang = abs(u[0] * v[0] + u[1] * v[1]) / (lu * lv)
    if cosang < math.cos(math.radians(tol_deg)):
        return 0.0, 1e9
    ux, uy = u[0] / lu, u[1] / lu
    s0 = (a.a[0] - t.a[0]) * ux + (a.a[1] - t.a[1]) * uy
    s1 = (a.b[0] - t.a[0]) * ux + (a.b[1] - t.a[1]) * uy
    lo, hi = max(0.0, min(s0, s1)), min(lu, max(s0, s1))
    if hi <= lo:
        return 0.0, 1e9
    mid = (lo + hi) / 2
    px, py = t.a[0] + ux * mid, t.a[1] + uy * mid
    # distance from that point to the aggressor's line
    d = abs((px - a.a[0]) * (v[1] / lv) - (py - a.a[1]) * (v[0] / lv))
    return hi - lo, d - (t.width + a.width) / 2


def auto_planes(board, routing_layers, frac=0.3):
    """Copper layers (not routed on) whose zones cover at least ``frac`` of the board."""
    if board.outline is None:
        return []
    area = board.outline.area
    cov = collections.defaultdict(list)
    for net, layers, g in board.zones:
        for ly in layers:
            cov[ly].append(g)
    return [ly for ly, gs in cov.items() if ly not in routing_layers and unary_union(gs).intersection(board.outline).area >= frac * area]


def plane_nets(board, planes):
    out = collections.defaultdict(set)
    for net, layers, g in board.zones:
        for ly in layers:
            if ly in planes and net:
                out[ly].add(net)
    return out


def read_pin_delays(path):
    """Pin -> delay (ps). Accepts Vivado's package-pin CSV export (columns 'Pin' and
    'Min/Max Trace Delay (ps)', the mean is used) or a plain 'pin,delay_ps' file."""
    out = {}
    with open(path, newline="", encoding="utf-8-sig") as f:
        rows = [r for r in csv.reader(f) if r and not r[0].startswith("#")]
    if not rows:
        return out
    head = [h.strip().lower() for h in rows[0]]
    if any("delay" in h for h in head):
        pc = next(i for i, h in enumerate(head) if h in ("pin", "pin number", "pin name", "package pin") or h.startswith("pin"))
        dcols = [i for i, h in enumerate(head) if "delay" in h]
        for r in rows[1:]:
            try:
                vals = [float(r[i]) for i in dcols if r[i].strip()]
            except (ValueError, IndexError):
                continue
            if vals:
                out[r[pc].strip()] = sum(vals) / len(vals)
    else:
        for r in rows:
            try:
                out[r[0].strip()] = float(r[1])
            except (ValueError, IndexError):
                continue
    return out
