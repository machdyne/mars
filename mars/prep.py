"""Turn a Job into the core router's input files.

Obstacles are stored as a *two-owner distance field*: for every cell and
layer, the distance to the nearest copper (``d1``) and its owner (``o1``), and
the distance to the nearest copper owned by anyone else (``d2``). A routed
object ``n`` then sees the distance ``d1`` if ``o1 != n`` and ``d2`` otherwise,
so one field serves every net and every clearance value.

Owners: 1..N are routing objects (both nets of a pair share the pair's id),
0 is any other copper.
"""

import math
import os

import numpy as np
import shapely
from shapely.geometry import Point

UMAX = 65535


class Grid:
    def __init__(self, x0, y0, x1, y1, res):
        self.res = res
        self.x0 = math.floor(x0 / res) * res
        self.y0 = math.floor(y0 / res) * res
        self.nx = int(math.ceil((x1 - self.x0) / res)) + 1
        self.ny = int(math.ceil((y1 - self.y0) / res)) + 1

    def xy(self, i, j):
        return self.x0 + i * self.res, self.y0 + j * self.res

    def ij(self, x, y):
        return int(round((x - self.x0) / self.res)), int(round((y - self.y0) / self.res))

    def window(self, bounds, pad):
        x0, y0, x1, y1 = bounds
        i0 = max(int(math.floor((x0 - pad - self.x0) / self.res)), 0)
        j0 = max(int(math.floor((y0 - pad - self.y0) / self.res)), 0)
        i1 = min(int(math.ceil((x1 + pad - self.x0) / self.res)), self.nx - 1)
        j1 = min(int(math.ceil((y1 + pad - self.y0) / self.res)), self.ny - 1)
        if i1 < i0 or j1 < j0:
            return None
        xs = self.x0 + np.arange(i0, i1 + 1) * self.res
        ys = self.y0 + np.arange(j0, j1 + 1) * self.res
        X, Y = np.meshgrid(xs, ys)
        return i0, j0, i1, j1, X, Y


class Field:
    """Two-owner distance field for one layer (micrometres)."""

    def __init__(self, g):
        self.d1 = np.full((g.ny, g.nx), UMAX, np.uint16)
        self.o1 = np.zeros((g.ny, g.nx), np.int32)
        self.d2 = np.full((g.ny, g.nx), UMAX, np.uint16)

    def add(self, sl, dist_mm, owner):
        d = np.clip(np.round(np.maximum(dist_mm, 0) * 1000), 0, UMAX).astype(np.uint16)
        d1, o1, d2 = self.d1[sl], self.o1[sl], self.d2[sl]
        same = o1 == owner
        better = (~same) & (d < d1)
        second = (~same) & (~better) & (d < d2)
        # same owner as the nearest: tighten d1
        d1n = np.where(same, np.minimum(d1, d), d1)
        # new nearest: old nearest becomes second
        d2n = np.where(better, d1, np.where(second, d, d2))
        o1n = np.where(better, owner, o1)
        d1n = np.where(better, d, d1n)
        self.d1[sl], self.o1[sl], self.d2[sl] = d1n, o1n, d2n


# ---------------------------------------------------------------- signed distances
def _rot(X, Y, cx, cy, ang):
    a = math.radians(ang)
    c, s = math.cos(a), math.sin(a)
    dx, dy = X - cx, Y - cy
    return dx * c - dy * s, dx * s + dy * c


def dist_pad(p, X, Y):
    if p.shape == "circle":
        return np.hypot(X - p.x, Y - p.y) - p.w / 2
    if p.shape in ("rect", "roundrect", "oval", "trapezoid"):
        lx, ly = _rot(X, Y, p.x, p.y, p.angle)
        hw, hh = p.w / 2, p.h / 2
        if p.shape == "oval":
            r = min(hw, hh)
        elif p.shape == "roundrect":
            r = min(p.w, p.h) * 0.25
            r = min(r, hw, hh)
        else:
            r = 0.0
        qx, qy = np.abs(lx) - (hw - r), np.abs(ly) - (hh - r)
        out = np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0)
        return out - r
    return dist_geom(p.geom, X, Y)


def dist_seg(a, b, w, X, Y):
    ax, ay = a
    vx, vy = b[0] - ax, b[1] - ay
    L2 = vx * vx + vy * vy or 1e-12
    t = np.clip(((X - ax) * vx + (Y - ay) * vy) / L2, 0, 1)
    return np.hypot(X - ax - t * vx, Y - ay - t * vy) - w / 2


def dist_geom(geom, X, Y):
    pts = shapely.points(X.ravel(), Y.ravel())
    d = shapely.distance(geom, pts).reshape(X.shape)
    inside = shapely.contains_xy(geom, X.ravel(), Y.ravel()).reshape(X.shape)
    return np.where(inside, -0.001, d)


# ---------------------------------------------------------------- build
def build(job, workdir, log=print):
    os.makedirs(workdir, exist_ok=True)
    b = job.board
    g = Grid(*job.area, job.grid)
    L = len(job.layers)
    lidx = {n: i for i, n in enumerate(job.layers)}
    owner_of = {}
    for r in job.rnets:
        for n in r.nets:
            owner_of[n] = r.owner
    classes = list(job.classes.values())
    # largest distance any check needs (field values beyond this are irrelevant)
    dmax = 0.0
    for c in classes:
        ws = [c.width] + [w for w, _ in c.zones.values()]
        cs = [c.clearance] + [k for _, k in c.zones.values()]
        hw = (c.pitch / 2 + c.width / 2) if c.pair else max(ws) / 2
        vr = (c.pair_via_pitch / 2 + c.via_size / 2) if c.pair else c.via_size / 2
        dmax = max(dmax, max(hw, vr) + max(cs))
    dmax += 3 * job.grid
    fields = [Field(g) for _ in range(L)]
    allcu = Field(g)              # any copper layer (for vias)
    holes = Field(g)              # drilled holes (hole-to-hole)
    nogo = np.zeros((g.ny, g.nx), np.uint8)   # bit l: no track on layer l; bit 7: no via
    VIA = 1 << 7
    removed = set()
    if job.clear_existing:
        removed = set(owner_of) - set(getattr(job, "keep_nets", ()))

    def _disc(x, y, r):
        """Bounds of a disc: the window below is padded from the copper's extent, not from its centre
        (a 0.6 mm via was otherwise invisible from 0.53 mm away, where a 0.45 mm via is still too close)."""
        return (x - r, y - r, x + r, y + r)

    def add(field, bounds, dfun, owner):
        w = g.window(bounds, dmax)
        if w is None:
            return
        i0, j0, i1, j1, X, Y = w
        field.add((slice(j0, j1 + 1), slice(i0, i1 + 1)), dfun(X, Y), owner)

    # pads
    npads = 0
    for p in b.pads:
        own = owner_of.get(p.net, 0)
        bnd = p.geom.bounds
        f = lambda X, Y, p=p: dist_pad(p, X, Y)
        for ly in p.layers:
            if ly in lidx:
                add(fields[lidx[ly]], bnd, f, own)
            add(allcu, bnd, f, own)
        if p.drill > 0:
            add(holes, _disc(p.x, p.y, p.drill / 2), lambda X, Y, p=p: np.hypot(X - p.x, Y - p.y) - p.drill / 2, own)
            if not p.layers:   # NPTH: the hole blocks every layer
                for fl in fields + [allcu]:
                    add(fl, _disc(p.x, p.y, p.drill / 2), lambda X, Y, p=p: np.hypot(X - p.x, Y - p.y) - p.drill / 2, 0)
        npads += 1
    # existing tracks and vias (except those of routed nets when clear_existing)
    for t in b.tracks:
        if t.net in removed:
            continue
        own = owner_of.get(t.net, 0)
        mg = job.margin_of(t.net) if own == 0 else 0.0
        if t.mid is None:
            f = lambda X, Y, t=t, mg=mg: dist_seg(t.a, t.b, t.width, X, Y) - mg
        else:
            gg = t.geom().buffer(t.width / 2, 8)
            f = lambda X, Y, gg=gg, mg=mg: dist_geom(gg, X, Y) - mg
        bx = t.geom().bounds
        bnd = (bx[0] - t.width / 2, bx[1] - t.width / 2, bx[2] + t.width / 2, bx[3] + t.width / 2)
        if t.layer in lidx:
            add(fields[lidx[t.layer]], bnd, f, own)
        add(allcu, bnd, f, own)
    for v in b.vias:
        if v.net in removed:
            continue
        own = owner_of.get(v.net, 0)
        mg = job.margin_of(v.net) if own == 0 else 0.0
        # a via-to-track clearance above the class clearances: the kept via looks that much bigger
        mg += max(0.0, job.via_track_clearance - min((c.clearance for c in job.classes.values()), default=0.0))
        f = lambda X, Y, v=v, mg=mg: np.hypot(X - v.x, Y - v.y) - v.size / 2 - mg
        for fl in fields:
            add(fl, _disc(v.x, v.y, v.size / 2 + mg), f, own)
        # in the field new vias are tested against, a kept via is also bigger by what the via-to-via
        # clearance asks beyond the smallest clearance a new via may be held to
        mv = mg + max(0.0, job.via_clearance - min((min([c.clearance] + [k for _, k in c.zones.values()])
                                                        for c in job.classes.values()), default=0.0))
        fv = lambda X, Y, v=v, mv=mv: np.hypot(X - v.x, Y - v.y) - v.size / 2 - mv
        add(allcu, _disc(v.x, v.y, v.size / 2 + mv), fv, own)
        # hole to hole holds between vias of one net too: a kept via of a net that is being
        # completed counts as anybody's hole, unless it sits in one of the net's pads (the new
        # track has to be able to leave that pad)
        hown = own
        if own and v.net in getattr(job, "complete_nets", ()) and not any(p.net == v.net and dist_pad(p, np.array([[v.x]]), np.array([[v.y]]))[0, 0] < 1e-3 for p in b.pads):
            hown = 0
        add(holes, _disc(v.x, v.y, v.drill / 2), lambda X, Y, v=v: np.hypot(X - v.x, Y - v.y) - v.drill / 2, hown)
    # reserved via sites (pads of nets routed later)
    for p_, vs_, vd_ in job.reserved_pads():
        f = lambda X, Y, p_=p_, vs_=vs_: np.hypot(X - p_.x, Y - p_.y) - vs_ / 2
        for fl in fields + [allcu]:
            add(fl, _disc(p_.x, p_.y, vs_ / 2), f, 0)
        add(holes, _disc(p_.x, p_.y, vd_ / 2), lambda X, Y, p_=p_, vd_=vd_: np.hypot(X - p_.x, Y - p_.y) - vd_ / 2, 0)
    # copper kept from the old route (`keep` regions): owned by its routing object
    for net, (kts, kvs) in getattr(job, "kept", {}).items():
        own = owner_of.get(net, 0)
        for t in kts:
            f = (lambda X, Y, t=t: dist_seg(t.a, t.b, t.width, X, Y)) if t.mid is None else \
                (lambda X, Y, gg=t.geom().buffer(t.width / 2, 8): dist_geom(gg, X, Y))
            bnd = t.geom().bounds
            if t.layer in lidx:
                add(fields[lidx[t.layer]], bnd, f, own)
            add(allcu, bnd, f, own)
        for v in kvs:
            f = lambda X, Y, v=v: np.hypot(X - v.x, Y - v.y) - v.size / 2
            for fl in fields + [allcu]:
                add(fl, _disc(v.x, v.y, v.size / 2), f, own)
            add(holes, _disc(v.x, v.y, v.drill / 2), lambda X, Y, v=v: np.hypot(X - v.x, Y - v.y) - v.drill / 2, own)
    # copper zones of other nets are left out: they are refilled after routing (KiCad's zone fill
    # keeps its own clearance). Rule areas (keep-outs) and job keep-outs block.
    X, Y = np.meshgrid(g.x0 + np.arange(g.nx) * g.res, g.y0 + np.arange(g.ny) * g.res)
    for ra in b.rule_areas:
        inside = shapely.contains_xy(ra.geom, X, Y)
        bits = 0
        if ra.no_tracks:
            for ly in ra.layers:
                if ly in lidx:
                    bits |= 1 << lidx[ly]
        if ra.no_vias:
            bits |= VIA
        nogo[inside] |= bits
    for k in job.keepouts:
        inside = shapely.contains_xy(k["geom"], X, Y)
        bits = 0
        if k["tracks"]:
            for ly in k["layers"]:
                if ly in lidx:
                    bits |= 1 << lidx[ly]
        if k["vias"]:
            bits |= VIA
        nogo[inside] |= bits
    # board edge: distance to the outline (0 outside)
    if b.outline is not None:
        inside = shapely.contains_xy(b.outline, X, Y)
        edge = np.zeros((g.ny, g.nx), np.uint16)
        bd = b.outline.boundary
        # distance only matters near the edge; compute it in a band
        near = inside.copy()
        dist = np.full((g.ny, g.nx), UMAX, np.float64)
        band = shapely.contains_xy(bd.buffer(dmax + job.edge_clearance + 1.0), X, Y) & inside
        if band.any():
            pts = shapely.points(X[band], Y[band])
            dist[band] = shapely.distance(bd, pts) * 1000
        edge = np.where(inside, np.clip(dist, 0, UMAX), 0).astype(np.uint16)
    else:
        edge = np.full((g.ny, g.nx), UMAX, np.uint16)
    voff = np.zeros((3, g.ny, g.nx), np.int8)
    # vias must not land on SMD pads (except a BGA ball's centre where allowed)
    vmax = max((c.pair_via_pitch / 2 + c.via_size / 2) if c.pair else c.via_size / 2 for c in classes)
    for p in b.pads:
        mode = job.vias_in_pads.get(p.ref, "no")
        if mode == "any":
            continue
        w = g.window(p.geom.bounds, vmax)
        if w is None:
            continue
        i0, j0, i1, j1, Xw, Yw = w
        m = dist_pad(p, Xw, Yw) < vmax
        sub = nogo[j0:j1 + 1, i0:i1 + 1]
        sub[m] |= VIA
        if mode == "centre":
            ci, cj = g.ij(p.x, p.y)
            if 0 <= ci < g.nx and 0 <= cj < g.ny:
                nogo[cj, ci] &= ~VIA & 0xFF
                # the via will sit on the pad's centre, not on the cell's: the core stamps its
                # halo from the true position (a quarter of a cell matters between BGA balls)
                cx, cy = g.xy(ci, cj)
                voff[0, cj, ci] = 1
                voff[1, cj, ci] = int(round((p.x - cx) * 1000))
                voff[2, cj, ci] = int(round((p.y - cy) * 1000))
    voff.tofile(os.path.join(workdir, "voff.bin"))
    # zones (neck-down regions)
    zone = np.zeros((g.ny, g.nx), np.uint8)
    for zi, z in enumerate(job.zones, start=1):
        zone[shapely.contains_xy(z.geom, X, Y)] = zi
    # ---- write
    stack = np.stack([f.d1 for f in fields] + [allcu.d1, holes.d1])
    stack.tofile(os.path.join(workdir, "d1.bin"))
    np.stack([f.o1 for f in fields] + [allcu.o1, holes.o1]).tofile(os.path.join(workdir, "o1.bin"))
    np.stack([f.d2 for f in fields] + [allcu.d2, holes.d2]).tofile(os.path.join(workdir, "d2.bin"))
    edge.tofile(os.path.join(workdir, "edge.bin"))
    nogo.tofile(os.path.join(workdir, "nogo.bin"))
    # pairs leave every reserved pad room for one narrow track to escape beside it
    pn_file = os.path.join(workdir, "pairnogo.bin")
    if os.path.exists(pn_file):
        os.remove(pn_file)
    job.pair_nogo = None
    res_pads = job.reserved_pads()
    pcls = [c for c in classes if c.pair]
    if res_pads and pcls:
        png = np.zeros((g.ny, g.nx), np.uint8)
        nar = min([c.width for c in classes if not c.pair] + [w for c in classes if not c.pair for w, _ in c.zones.values()] or [0.1])
        for c in pcls:
            zc = min([c.clearance] + [k for _, k in c.zones.values()])
            rad = zc + nar + zc + c.pitch / 2 + c.width / 2
            for p_, _, _ in res_pads:
                w = g.window(p_.geom.bounds, rad)
                if w is None:
                    continue
                i0, j0, i1, j1, X, Y = w
                m = dist_pad(p_, X, Y) < rad
                bits = 0
                for ly in p_.layers:
                    if ly in lidx:
                        bits |= 1 << lidx[ly]
                png[j0:j1 + 1, i0:i1 + 1] |= (m * bits).astype(np.uint8)
        png.tofile(pn_file)
        job.pair_nogo = png
    zone.tofile(os.path.join(workdir, "zone.bin"))
    write_classes(job, classes, workdir)
    write_delays(job, classes, workdir, log)
    write_nets(job, g, classes, workdir, log, fields=fields, holes=holes, allcu=allcu)
    with open(os.path.join(workdir, "grid.txt"), "w") as f:
        f.write("%d %d %d %.9g %.9g %.9g %d\n" % (g.nx, g.ny, L, g.res, g.x0, g.y0, len(job.zones)))
    log("grid %d x %d x %d layers at %.3f mm, %d pads, %d routing objects (%d pairs)"
        % (g.nx, g.ny, L, g.res, npads, len(job.rnets), sum(r.is_pair for r in job.rnets)))
    return g


def write_classes(job, classes, wd):
    with open(os.path.join(wd, "classes.txt"), "w") as f:
        f.write("%d %.9g %.9g %.9g\n" % (len(classes), job.edge_clearance, job.hole_clearance, job.hole_copper))
        for ci, c in enumerate(classes):
            c.index = ci
            lm = sum(1 << l for l in c.layers)
            # per zone (0 = outside every zone): half width and clearance of what is routed
            zs = []
            for z in range(len(job.zones) + 1):
                w, k = c.zones.get(z, (c.width, c.clearance)) if z else (c.width, c.clearance)
                k += job.clearance_margin        # room for what rounding the corners takes between two routed objects
                if c.pair:
                    w = c.width          # pairs are not necked down
                hw = (c.pitch / 2 + w / 2) if c.pair else w / 2
                zs.append("%.9g %.9g" % (hw, k))
            vr = (c.pair_via_pitch / 2 + c.via_size / 2) if c.pair else c.via_size / 2
            vd = (c.pair_via_pitch / 2 + c.via_drill / 2) if c.pair else c.via_drill / 2
            lc = " ".join("%.9g" % c.layer_cost.get(l, 1.0) for l in range(len(job.layers)))
            f.write("%d %d %.9g %.9g %.9g %.9g %.9g %.9g %s | %s | %.9g\n" % (
                int(c.pair), lm, vr, vd, c.via_size / 2, c.via_drill / 2, c.via_cost,
                (c.width / 2 if not c.pair else c.pitch / 2 + c.width / 2), lc, " ".join(zs),
                max(c.meander_gap, c.clearance)))
        # extra spacing between classes (crosstalk rules), applied outside neck-down zones
        for a in classes:
            f.write(" ".join("%.9g" % job.spacing(a, b) for b in classes) + "\n")
        f.write("%d %.6g\n" % (int(job.spacing_mode == "soft"), job.spacing_weight))
        # pairs: track offset from the centreline, and the P/N skew a split end may leave
        f.write(" ".join("%.9g" % (c.pitch / 2 if c.pair else 0.0) for c in classes) + "\n")
        f.write("%.6g\n" % job.pair_skew_max)
        # via to track clearance (0: only the class clearances)
        f.write("%.9g\n" % job.via_track_clearance)
        # via to via clearance (0: class and zone clearances)
        f.write("%.9g\n" % job.via_clearance)


def write_delays(job, classes, wd, log=print):
    """Delay per mm (ps) for each class on each routing layer, from the field solver (1.0 without a stackup)."""
    rows = []
    try:
        from .si import SI
        si = SI(job, job.board)
        for c in classes:
            rows.append([si.pps(ly, c.width) for ly in job.layers])
        log("delay per mm: " + ", ".join("%s %.2f ps" % (ly, si.pps(ly, classes[0].width)) for ly in job.layers))
    except Exception as e:      # no stackup: lengths only
        if any(g.unit == "ps" for g in job.groups):
            raise
        rows = [[1.0] * len(job.layers) for _ in classes]
    with open(os.path.join(wd, "delay.txt"), "w") as f:
        for r in rows:
            f.write(" ".join("%.6f" % v for v in r) + "\n")


def write_nets(job, g, classes, wd, log=print, fields=None, holes=None, allcu=None):
    lidx = {n: i for i, n in enumerate(job.layers)}

    def lmask(layers, cls):
        m = 0
        for ly in layers:
            if ly in lidx and lidx[ly] in cls.layers:
                m |= 1 << lidx[ly]
        return m

    from shapely.strtree import STRtree
    all_pads = list(job.board.pads)
    pad_index = STRtree([q.geom for q in all_pads])
    lines = [str(len(job.rnets))]
    for r in job.rnets:
        c = r.cls
        terms = []
        if r.is_pair:
            launch_sides = []
            for pp, pn in r.pads:
                mx, my = (pp.x + pn.x) / 2, (pp.y + pn.y) / 2
                ax_, ay_ = pn.x - pp.x, pn.y - pp.y
                la = math.hypot(ax_, ay_) or 1.0
                nx_, ny_ = ay_ / la, -ax_ / la          # normal to the P-N axis
                ext = 0.0
                for p in (pp, pn):
                    for gg in getattr(p.geom, "geoms", [p.geom]):
                        for (qx, qy) in gg.exterior.coords:
                            ext = max(ext, abs((qx - p.x) * nx_ + (qy - p.y) * ny_))
                # launch points in front of / behind the pad pair: the centreline ends there and
                # the two tracks fan out to the pads
                D = ext + max(0.35, c.pitch)
                cells = []
                if job.pair_escape.get(pp.ref) == "stubs":
                    # trunk + stubs: the coupled part ends at a gate in a band just outside the
                    # footprint; P and N are routed from their balls to the gate as single nets later
                    # gate cells: the nearest places to the balls where the pair fits side by side
                    # (static copper only), on any of its layers
                    cells, dm = [], 0
                    R = job.gate_reach
                    kend = len(terms)
                    loose_end = bool(getattr(r, "loose", None) and r.loose[kend])
                    etaps = list(r.taps[kend]) if loose_end and r.taps else []
                    if etaps:
                        # the gate must also be near the taps (terminations): widen the window to them
                        R = max(R, max(math.hypot(q.x - mx, q.y - my) for q in etaps) + 1.0)
                    w = g.window((mx - R, my - R, mx + R, my + R), 0)
                    if w is not None and fields is not None:
                        i0, j0, i1, j1, Xw, Yw = w
                        sl = (slice(j0, j1 + 1), slice(i0, i1 + 1))
                        rr = np.hypot(Xw - mx, Yw - my)
                        need = c.pitch / 2 + c.width / 2 + min([c.clearance] + [k for _, k in c.zones.values()])
                        hd = np.where(holes.o1[sl] == r.owner, holes.d2[sl], holes.d1[sl]) * 1e-3
                        best = None
                        masks = {}
                        # where can a single narrow track from each ball get to, and how far is it
                        # (static copper only; vias where one fits)? A gate must be near both balls
                        # by that measure, and about as far from one as from the other.
                        zc_ = min([c.clearance] + [k for _, k in c.zones.values()])
                        dP = _stub_reach(job, g, c, r.owner, pp, fields, holes, allcu, (i0, j0, i1, j1), zc_)
                        dN = _stub_reach(job, g, c, r.owner, pn, fields, holes, allcu, (i0, j0, i1, j1), zc_)
                        if not hasattr(job, "reach_maps"):
                            job.reach_maps = {}
                        job.reach_maps[(r.id, len(terms))] = (i0, j0, dP, dN)
                        off = int(round(c.pitch / 2 / g.res)) + 1
                        # the pair's own pads count as its copper in the fields, but P must not end
                        # on N's pad (nor N on P's): keep the gate a pair's half-width off all of them
                        own_far = np.ones(Xw.shape, bool)
                        for q in all_pads:
                            if q.net in r.nets and q.geom.distance(Point(mx, my)) < R + 2:
                                dd = shapely.distance(q.geom, shapely.points(Xw.ravel(), Yw.ravel())).reshape(Xw.shape)
                                own_far &= dd >= need + 2 * g.res    # outside the trunk's avoid disc (avoid.txt)
                        dT = [_stub_reach(job, g, c, r.owner, q, fields, holes, allcu, (i0, j0, i1, j1), zc_) for q in etaps]
                        for l in c.layers:
                            f = fields[l]
                            eff = np.where(f.o1[sl] == r.owner, f.d2[sl], f.d1[sl]) * 1e-3
                            ok = own_far & (eff >= need - 1e-4) & (hd >= c.pitch / 2 + c.width / 2 + job.hole_copper - 1e-4) & (rr >= job.gate_band[0])
                            if getattr(job, "pair_nogo", None) is not None:
                                ok &= (job.pair_nogo[sl] >> l & 1) == 0
                            # the two tracks end half a pitch either side of the centreline cell: take
                            # the better of the cells around it for each
                            from scipy import ndimage as _nd
                            a_ = _nd.minimum_filter(dP[l], size=2 * off + 1, mode="nearest")
                            b_ = _nd.minimum_filter(dN[l], size=2 * off + 1, mode="nearest")
                            far = np.maximum(a_, b_)
                            if etaps:
                                # stubs to the taps count too: the gate is judged by the longest stub
                                for dq in dT:
                                    far = np.maximum(far, _nd.minimum_filter(dq[l], size=2 * off + 1, mode="nearest"))
                            # a loose end's stubs are evened out afterwards: no balance asked of the gate
                            ok &= np.isfinite(far) & (loose_end | (np.abs(a_ - b_) <= 0.7 * job.pair_skew_max))
                            masks[l] = (ok, far)
                            if os.environ.get("MARS_GATE_DEBUG"):
                                log("    gate %s@%s layer %d: fit %d, reachP %d, reachN %d, both %d, ok %d" % (
                                    r.name, pp.ref, l, int(((eff >= need - 1e-4) & (rr >= job.gate_band[0])).sum()),
                                    int(np.isfinite(a_).sum()), int(np.isfinite(b_).sum()), int(np.isfinite(far).sum()), int(ok.sum())))
                            if ok.any():
                                m_ = float(far[ok].min())
                                best = m_ if best is None else min(best, m_)
                        if best is not None and job.gate_joint:
                            jm = _joint_gates(job, g, c, r.owner, pp, pn, fields, holes, allcu, (i0, j0, i1, j1), zc_, masks, off, log,
                                              balance=not loose_end)
                            if etaps:
                                # the taps' reach still counts towards the longest stub
                                jm = {l: (jm[l][0] & masks[l][0], np.maximum(jm[l][1], masks[l][1])) for l in jm}
                            if any(m[0].any() for m in jm.values()):
                                masks = jm
                                best = min(float(m[1][m[0]].min()) for m in jm.values() if m[0].any())
                            else:
                                log("    %s at %s: no gate holds both stubs; using each ball's own reach" % (r.name, pp.ref))
                        if best is not None:
                            cs = set()
                            for l, (ok, far) in masks.items():
                                if not ok.any():
                                    continue
                                # per layer: the cells nearest to both balls on that layer
                                sel = ok & (far <= float(far[ok].min()) + job.gate_band[1])
                                if sel.any():
                                    dm |= 1 << l
                                    jj, ii = np.nonzero(sel)
                                    cs.update(int((j0 + a) * g.nx + (i0 + bb)) for a, bb in zip(jj, ii))
                            cells = sorted(cs)
                    if not cells:
                        log("  warning: pair %s: no gate cells outside %s" % (r.name, pp.ref))
                    launch_sides.append(None)
                    pi_, pj_ = g.ij(pp.x, pp.y)
                    mi_, mj_ = g.ij(mx, my)
                    # an end grouped by place (terminations, pins apart): the stubs are evened out
                    # afterwards, so the core does not hold the gate to the split-end skew limit
                    loose = (1 << 29) if getattr(r, "loose", None) and r.loose[len(terms)] else 0
                    terms.append((dm | (1 << 30) | loose, 0, cells, [], pj_ * g.nx + pi_, mj_ * g.nx + mi_))
                    continue
                if job.pair_escape.get(pp.ref) == "split":
                    # split end: the centreline may end anywhere on a ring around the pad pair;
                    # the emitter routes P and N from there to their own pads
                    r1, r2 = 0.6 * la, 1.3 * la
                    w = g.window((mx - r2, my - r2, mx + r2, my + r2), 0)
                    if w is not None:
                        i0, j0, i1, j1, Xw, Yw = w
                        rr = np.hypot(Xw - mx, Yw - my)
                        ring = (rr >= r1) & (rr <= r2)
                        if fields is not None:
                            # keep ring cells from which both pads can be reached by a single track,
                            # each around the other's pad (static copper only)
                            ring &= _fan_reach(job, g, c, r.id, pp, pn, fields, holes, (i0, j0, i1, j1, Xw, Yw),
                                               lmask(set(pp.layers) & set(pn.layers), c) |
                                               (sum(1 << l for l in c.layers) if job.vias_in_pads.get(pp.ref) == "centre" else 0))
                        jj, ii = np.nonzero(ring)
                        cells = [int((j0 + a) * g.nx + (i0 + bb)) for a, bb in zip(jj, ii)]
                        if not cells:
                            log("  warning: pair %s: no launch point at %s from which both pads can be reached" % (r.name, pp.ref))
                    launch_sides.append(None)
                    dm = lmask(set(pp.layers) & set(pn.layers), c)
                    vm, vp = 0, []
                    if job.vias_in_pads.get(pp.ref) == "centre":
                        vm = sum(1 << l for l in c.layers) & ~dm
                        vp = [g.ij(q.x, q.y)[1] * g.nx + g.ij(q.x, q.y)[0] for q in (pp, pn)]
                    pi_, pj_ = g.ij(pp.x, pp.y)
                    mi_, mj_ = g.ij(mx, my)
                    terms.append((dm | (1 << 30), vm, cells, vp, pj_ * g.nx + pi_, mj_ * g.nx + mi_))
                    continue
                # launch on the open side of the pad pair: the side with fewer other pads nearby
                # (a BGA's outside, a connector's front), so the pair never threads between its pads
                def crowd(sgn):
                    lx, ly_ = mx + sgn * nx_ * D, my + sgn * ny_ * D
                    return sum(1 for q in pad_index.query(Point(lx, ly_).buffer(1.5))
                               if all_pads[q] not in (pp, pn) and all_pads[q].geom.distance(Point(lx, ly_)) < 1.5)
                sides = sorted((1, -1), key=crowd)
                if crowd(sides[0]) < crowd(sides[1]):
                    sides = sides[:1]
                launch_sides.append((sides, pp, pn, mx, my, nx_, ny_, D))
                for sgn in sides:
                    lx, ly_ = mx + sgn * nx_ * D, my + sgn * ny_ * D
                    ci, cj = g.ij(lx, ly_)
                    cells += [(cj + dj) * g.nx + (ci + di) for dj in (-1, 0, 1) for di in (-1, 0, 1)
                              if 0 <= ci + di < g.nx and 0 <= cj + dj < g.ny]
                dm = lmask(set(pp.layers) & set(pn.layers), c)
                vm = 0
                vp = []
                if job.vias_in_pads.get(pp.ref) == "centre":
                    vm = sum(1 << l for l in c.layers) & ~dm
                    vp = [g.ij(q.x, q.y)[1] * g.nx + g.ij(q.x, q.y)[0] for q in (pp, pn)]
                pi_, pj_ = g.ij(pp.x, pp.y)
                mi_, mj_ = g.ij(mx, my)
                terms.append((dm, vm, cells, vp, pj_ * g.nx + pi_, mj_ * g.nx + mi_))
        else:
            cuts = getattr(job, "cuts", {}).get(r.nets[0], []) if r.gate is None else []
            if r.gate is not None:
                ly, x, y, u, kl = r.gate
                # the stub starts at the end of the trunk's lead (one cell on from its gate point):
                # the cells around that point, so the first step stays close to the copper
                x2, y2 = x + u[0] * kl * g.res, y + u[1] * kl * g.res
                ci, cj = g.ij(x2, y2)
                cells = [(cj + dj) * g.nx + (ci + di) for dj in (-1, 0, 1) for di in (-1, 0, 1)
                         if 0 <= ci + di < g.nx and 0 <= cj + dj < g.ny]
                # (and around the gate point itself: beyond it there may be no room at all)
                gi_, gj_ = g.ij(x, y)
                cells += [c_ for c_ in ((gj_ + dj) * g.nx + (gi_ + di) for dj in (-1, 0, 1) for di in (-1, 0, 1)
                                        if 0 <= gi_ + di < g.nx and 0 <= gj_ + dj < g.ny) if c_ not in cells]
                terms.append((1 << lidx[ly], 0, cells, [], cj * g.nx + ci, cj * g.nx + ci))
            for p in r.pads:
                pc = [q for q in cuts if q[3] is p and (q[0] in lidx or q[0] is None)]
                if pc:
                    # the kept escape of this pad ends here: route from its cut end(s)
                    cells, dm = [], 0
                    for (ly, x, y, _) in pc:
                        u = job.cut_dir.get((r.nets[0], ly, round(x, 6), round(y, 6)))
                        if u is not None:      # start a little beyond the cut, along the kept track
                            x, y = x + u[0] * 2 * g.res, y + u[1] * 2 * g.res
                        ci, cj = g.ij(x, y)
                        dm |= (1 << lidx[ly]) if ly is not None else sum(1 << l for l in c.layers)
                        cells += [(cj + dj) * g.nx + (ci + di) for dj in (-1, 0, 1) for di in (-1, 0, 1)
                                  if 0 <= ci + di < g.nx and 0 <= cj + dj < g.ny]
                    ci, cj = g.ij(pc[0][1], pc[0][2])
                    terms.append((dm & lmask(job.layers, c), 0, cells, [], cj * g.nx + ci, cj * g.nx + ci))
                    continue
                dm = lmask(p.layers, c)
                if not dm:
                    continue
                w = g.window(p.geom.bounds, 0)
                cells = []
                if w is not None:
                    i0, j0, i1, j1, Xw, Yw = w
                    hw = c.width / 2
                    # track end inside the pad, at least a quarter width in from its edge
                    m = dist_pad(p, Xw, Yw) <= -min(hw / 2, 0.02)
                    jj, ii = np.nonzero(m)
                    cells = [int((j0 + a) * g.nx + (i0 + bb)) for a, bb in zip(jj, ii)]
                ci, cj = g.ij(p.x, p.y)
                centre = cj * g.nx + ci
                if not cells:
                    cells = [centre]
                if job.vias_in_pads.get(p.ref) == "centre":
                    cells = [centre]
                terms.append((dm, 0, cells, [], centre, centre))
        if r.is_pair and len(launch_sides) == 2 and all(x is not None and len(x[0]) == 1 for x in launch_sides):
            # both ends have one open side: check that P stays on the same side of the pair
            def pside(x, outward):
                (sg,), pp, pn, mx, my, nx_, ny_, D = x
                dx, dy = sg * nx_, sg * ny_
                if not outward:
                    dx, dy = -dx, -dy
                lx, ly_ = mx + sg * nx_ * D, my + sg * ny_ * D
                return (dx * (pp.y - ly_) - dy * (pp.x - lx)) > 0
            if pside(launch_sides[0], True) != pside(launch_sides[1], False):
                log("  warning: pair %s has P and N on opposite sides at its two ends; mars does not swap P/N, "
                    "so it cannot route this pair. Swap the pins at one end." % r.name)
        if len(terms) < 2:
            raise ValueError("%s has fewer than two reachable terminals" % r.name)
        lines.append("%d %d %d %s" % (r.id, c.index, len(terms), r.name.replace(" ", "_")))
        for dm, vm, cells, vp, centre, mid in terms:
            lines.append("%d %d %d %d %d %d %s %s" % (dm, vm, centre, mid, len(cells), len(vp),
                                                  " ".join(map(str, cells)), " ".join(map(str, vp))))
    with open(os.path.join(wd, "avoid.txt"), "w") as f:
        # a pair trunk stays clear of its own balls, so each can still take a via and a stub
        for r in job.rnets:
            if not r.is_pair:
                continue
            c = r.cls
            rad = c.via_size / 2 + min([c.clearance] + [k for _, k in c.zones.values()]) + c.pitch / 2 + c.width / 2 + g.res
            for k, (pp, pn) in enumerate(r.pads):
                if job.pair_escape.get(pp.ref) == "stubs":
                    for q in [pp, pn] + list((r.taps or [[]] * len(r.pads))[k]):
                        i_, j_ = g.ij(q.x, q.y)
                        # a large pad (a connector's through-hole pin) keeps the trunk off by its own size
                        rq = max(math.hypot(x_ - q.x, y_ - q.y) for gg in getattr(q.geom, "geoms", [q.geom])
                                 for x_, y_ in gg.exterior.coords)
                        rr_ = rad - c.via_size / 2 + max(c.via_size / 2, rq)
                        f.write("%d %d %d %d\n" % (r.id, i_, j_, int(math.ceil(rr_ / g.res))))
        # detours: discs a pair goes around because it has to be longer and has no room to meander
        for rid, x_, y_, r_ in getattr(job, "detours", []):
            i_, j_ = g.ij(x_, y_)
            f.write("%d %d %d %d\n" % (abs(rid), i_, j_, int(round(r_ / g.res))))   # negative id: a banned gate, not a length detour
    with open(os.path.join(wd, "prio.txt"), "w") as f:
        for r in job.rnets:
            if r.gate is not None:
                f.write("%d %.3f\n" % (r.id, job.stub_priority))
            elif r.is_pair and job.pair_priority != 1.0:
                f.write("%d %.3f\n" % (r.id, job.pair_priority))
    with open(os.path.join(wd, "alias.txt"), "w") as f:
        for r in job.rnets:
            if r.owner != r.id:
                f.write("%d %d\n" % (r.id, r.owner))
    with open(os.path.join(wd, "nets.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")


def _fan_reach(job, g, c, owner, pp, pn, fields, holes, win, layers):
    """Window mask: cells from which a single track of the pair's width can reach P's pad and,
    separately, N's pad (each with the other pad as an obstacle) on one of ``layers``."""
    from scipy import ndimage
    i0, j0, i1, j1, Xw, Yw = win
    sl = (slice(j0, j1 + 1), slice(i0, i1 + 1))
    hw = c.width / 2
    zcl = min([c.clearance] + [k for _, k in c.zones.values()])
    o = c.pitch / 2
    rad = int(math.ceil(o / g.res))
    yy, xx = np.mgrid[-rad:rad + 1, -rad:rad + 1]
    disk = (xx * xx + yy * yy) <= rad * rad
    hd = np.where(holes.o1[sl] == owner, holes.d2[sl], holes.d1[sl]) * 1e-3
    out = np.zeros(Xw.shape, bool)
    vs = c.via_size / 2 if job.vias_in_pads.get(pp.ref) == "centre" else 0.0
    for l in range(len(fields)):
        if not (layers >> l & 1):
            continue
        f = fields[l]
        eff = np.where(f.o1[sl] == owner, f.d2[sl], f.d1[sl]) * 1e-3
        base = (eff >= hw + zcl - 1e-4) & (hd >= hw + job.hole_copper - 1e-4)
        both = np.ones(Xw.shape, bool)
        for me, other in ((pp, pn), (pn, pp)):
            dpo = dist_pad(other, Xw, Yw)
            if vs:                                   # pad plus its via-in-pad
                dpo = np.minimum(dpo, np.hypot(Xw - other.x, Yw - other.y) - vs)
            ok = base & (dpo >= hw + zcl - 1e-4)
            ok |= dist_pad(me, Xw, Yw) <= 0          # inside its own pad
            lab, _ = ndimage.label(ok, structure=np.ones((3, 3)))
            ci, cj = g.ij(me.x, me.y)
            ci, cj = ci - i0, cj - j0
            if not (0 <= cj < lab.shape[0] and 0 <= ci < lab.shape[1]) or lab[cj, ci] == 0:
                both[:] = False
                break
            comp = lab == lab[cj, ci]
            both &= ndimage.binary_dilation(comp, structure=disk)
        out |= both
    return out


def _stub_reach(job, g, c, owner, pad, fields, holes, allcu, win, zc, graph=False):
    """Shortest track length (mm) from ``pad`` to every cell of the window on every routing layer
    for a single narrow track of the pair's net, around static copper; inf where it cannot go.
    Layer changes cost 0.6 mm and need a legal via site (in the pad only where the footprint
    allows vias in pads)."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import dijkstra
    i0, j0, i1, j1 = win
    sl = (slice(j0, j1 + 1), slice(i0, i1 + 1))
    ny, nx = j1 - j0 + 1, i1 - i0 + 1
    L = len(fields)
    ws = [c.width] + [w for o in job.classes.values() if not o.pair for w, _ in o.zones.values()]
    hw = min(ws) / 2
    hd = np.where(holes.o1[sl] == owner, holes.d2[sl], holes.d1[sl]) * 1e-3
    legal = np.zeros((L, ny, nx), bool)
    lidx_ = {nm: k for k, nm in enumerate(job.layers)}
    # a stub may also run on its pad's own layer, where the trunk may not
    lays = sorted(set(c.layers) | {lidx_[ly] for ly in pad.layers if ly in lidx_})
    for l in lays:
        f = fields[l]
        eff = np.where(f.o1[sl] == owner, f.d2[sl], f.d1[sl]) * 1e-3
        legal[l] = (eff >= hw + zc - 1e-4) & (hd >= hw + job.hole_copper - 1e-4)
    ecu = np.where(allcu.o1[sl] == owner, allcu.d2[sl], allcu.d1[sl]) * 1e-3
    via = (ecu >= c.via_size / 2 + zc - 1e-4) & (hd >= c.via_drill / 2 + job.hole_clearance - 1e-4)
    # no via on a pad of a footprint that does not take vias in pads; in the centre where it does
    Xw = g.x0 + (i0 + np.arange(nx))[None, :] * g.res
    Yw = g.y0 + (j0 + np.arange(ny))[:, None] * g.res
    for q in job.board.pads:
        if q.x < Xw[0, 0] - 1 or q.x > Xw[0, -1] + 1 or q.y < Yw[0, 0] - 1 or q.y > Yw[-1, 0] + 1:
            continue
        mode = job.vias_in_pads.get(q.ref, "no")
        if mode == "any":
            continue
        d = dist_pad(q, Xw + 0 * Yw, Yw + 0 * Xw)
        on = d <= c.via_size / 2
        if mode == "centre":
            on &= np.hypot(Xw - q.x, Yw - q.y) > g.res * 0.75
        via &= ~on
    idx = np.arange(L * ny * nx).reshape(L, ny, nx)
    rows, cols, vals = [], [], []
    for dj, di, w in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.41421356), (1, -1, 1.41421356)):
        a = (slice(None), slice(0, ny - dj), slice(max(0, -di), nx - max(0, di)))
        b = (slice(None), slice(dj, ny), slice(max(0, di), nx - max(0, -di)))
        m = legal[a] & legal[b]
        rows.append(idx[a][m]); cols.append(idx[b][m]); vals.append(np.full(int(m.sum()), w * g.res))
    for x in range(len(lays)):
        for y in range(x + 1, len(lays)):
            m = via & legal[lays[x]] & legal[lays[y]]
            rows.append(idx[lays[x]][m]); cols.append(idx[lays[y]][m]); vals.append(np.full(int(m.sum()), 0.6))
    n = L * ny * nx
    gph = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)).tocsr()
    pi, pj = g.ij(pad.x, pad.y)
    lidx = {nm: k for k, nm in enumerate(job.layers)}
    starts = []
    for ly in pad.layers:
        if ly in lidx and 0 <= pj - j0 < ny and 0 <= pi - i0 < nx:
            # the track may start anywhere on its own pad
            for dj in (-1, 0, 1):
                for di in (-1, 0, 1):
                    jj, ii = pj - j0 + dj, pi - i0 + di
                    if 0 <= jj < ny and 0 <= ii < nx:
                        starts.append(idx[lidx[ly], jj, ii])
    if graph:
        return gph, starts, (L, ny, nx), hw
    if not starts:
        return np.full((L, ny, nx), np.inf)
    d = dijkstra(gph, directed=False, indices=starts, min_only=True)
    return d.reshape(L, ny, nx)


_GATE_CACHE = {}


def _joint_gates(job, g, c, owner, pp, pn, fields, holes, allcu, win, zc, masks, off, log, per_layer=40, balance=True):
    """Gate cells judged with both stubs together. A ball's reach on its own says nothing about
    the other stub: between BGA balls there is room for one track, and the stub routed second
    may have to go the long way round. For a thinned set of candidate cells, one stub is laid
    along its shortest way, the other is searched around it (and the reverse); a gate is kept
    when both come out finite and about equal, and is ranked by the longer of the two.
    Returns {layer: (ok, far)} like ``masks``."""
    from scipy.sparse import diags
    from scipy.sparse.csgraph import dijkstra
    from scipy import ndimage as nd
    key = (job.board_path, owner, pp.ref, pp.number, pn.number, tuple(win), round(zc, 4), tuple(sorted(masks)), balance,
           tuple(int(m[0].sum()) for _, m in sorted(masks.items())))
    if key in _GATE_CACHE:
        return _GATE_CACHE[key]
    gP, sP, (L, ny, nx), hw = _stub_reach(job, g, c, owner, pp, fields, holes, allcu, win, zc, graph=True)
    gN, sN, _, _ = _stub_reach(job, g, c, owner, pn, fields, holes, allcu, win, zc, graph=True)
    out = {l: (np.zeros_like(m[0]), np.full(m[1].shape, np.inf)) for l, m in masks.items()}
    if not sP or not sN:
        return out
    dP, prP = dijkstra(gP, directed=False, indices=sP, min_only=True, return_predecessors=True)[:2]
    dN, prN = dijkstra(gN, directed=False, indices=sN, min_only=True, return_predecessors=True)[:2]
    plane = ny * nx
    rt = (2 * hw + zc) / g.res                         # two stubs: centre distance below this is too close
    R = int(math.ceil(rt))
    yy, xx = np.mgrid[-R:R + 1, -R:R + 1]
    disc = np.hypot(xx, yy) < rt - 1e-6
    rv = (c.via_size / 2 + hw + zc) / g.res
    Rv = int(math.ceil(rv))
    yy, xx = np.mgrid[-Rv:Rv + 1, -Rv:Rv + 1]
    vdisc = np.hypot(xx, yy) < rv - 1e-6
    lim = 3.0 * job.gate_reach

    def lay(dA, prA, t):
        """Cells blocked by a stub laid from its pad to node t."""
        blk = np.zeros((L, ny, nx), bool)
        via = np.zeros((ny, nx), bool)
        n, prev_l = t, None
        guard = 0
        while n >= 0 and guard < 100000:
            l_, rem = divmod(int(n), plane)
            blk[l_].flat[rem] = True
            if prev_l is not None and prev_l != l_:
                via.flat[rem] = True
            prev_l = l_
            n = prA[n]
            guard += 1
        for l_ in range(L):
            if blk[l_].any():
                blk[l_] = nd.binary_dilation(blk[l_], structure=disc)
        if via.any():
            blk |= nd.binary_dilation(via, structure=vdisc)[None, :, :]
        return blk

    def around(d2, l, j, i, r, blk=None):
        """Nearest finite cell of d2 on layer l within r cells of (j, i): (length, node)."""
        j0_, j1_, i0_, i1_ = max(0, j - r), min(ny, j + r + 1), max(0, i - r), min(nx, i + r + 1)
        sub = d2[l, j0_:j1_, i0_:i1_].copy()
        if blk is not None:
            sub[blk[l, j0_:j1_, i0_:i1_]] = np.inf
        k = int(np.argmin(sub))
        v = float(sub.flat[k])
        jj, ii = divmod(k, sub.shape[1])
        return v, l * plane + (j0_ + jj) * nx + (i0_ + ii)

    dP3, dN3 = dP.reshape(L, ny, nx), dN.reshape(L, ny, nx)
    tested = kept = 0
    for l, (ok, far) in masks.items():
        cand = np.argwhere(ok)
        if not len(cand):
            continue
        order = np.argsort(far[ok], kind="stable")
        seen, pick = set(), []
        for k in order:
            j, i = (int(v) for v in cand[k])
            if (j // 2, i // 2) in seen:
                continue
            seen.add((j // 2, i // 2))
            pick.append((j, i))
            if len(pick) >= per_layer:
                break
        for j, i in pick:
            best = None
            for dA3, prA, gB, sB in ((dP3, prP, gN, sN), (dN3, prN, gP, sP)):
                la, ta = around(dA3, l, j, i, off)
                if not np.isfinite(la):
                    continue
                blk = lay(dA3.reshape(-1), prA, ta)
                keep = (~blk).reshape(-1).astype(float)
                if not any(keep[q] for q in sB):
                    continue
                D = diags(keep)
                gm = (D @ gB @ D).tocsr()
                gm.eliminate_zeros()
                dB = dijkstra(gm, directed=False, indices=[q for q in sB if keep[q]], min_only=True, limit=lim).reshape(L, ny, nx)
                lb, _ = around(dB, l, j, i, off + R, blk)
                if not np.isfinite(lb):
                    continue
                if best is None or max(la, lb) < max(best):
                    best = (la, lb)
            tested += 1
            if best is not None and (not balance or abs(best[0] - best[1]) <= 0.7 * job.pair_skew_max):
                out[l][0][j, i] = True
                out[l][1][j, i] = max(best)
                kept += 1
    if os.environ.get("MARS_GATE_DEBUG"):
        log("    gates %s/%s: %d of %d candidate cells hold both stubs" % (pp.ref, pp.number, kept, tested))
    _GATE_CACHE[key] = out
    return out
