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
            owner_of[n] = r.id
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
        removed = set(owner_of)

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
            add(holes, (p.x, p.y, p.x, p.y), lambda X, Y, p=p: np.hypot(X - p.x, Y - p.y) - p.drill / 2, own)
            if not p.layers:   # NPTH: the hole blocks every layer
                for fl in fields + [allcu]:
                    add(fl, (p.x, p.y, p.x, p.y), lambda X, Y, p=p: np.hypot(X - p.x, Y - p.y) - p.drill / 2, 0)
        npads += 1
    # existing tracks and vias (except those of routed nets when clear_existing)
    for t in b.tracks:
        if t.net in removed:
            continue
        own = owner_of.get(t.net, 0)
        if t.mid is None:
            f = lambda X, Y, t=t: dist_seg(t.a, t.b, t.width, X, Y)
        else:
            gg = t.geom().buffer(t.width / 2, 8)
            f = lambda X, Y, gg=gg: dist_geom(gg, X, Y)
        bnd = t.geom().bounds
        if t.layer in lidx:
            add(fields[lidx[t.layer]], bnd, f, own)
        add(allcu, bnd, f, own)
    for v in b.vias:
        if v.net in removed:
            continue
        own = owner_of.get(v.net, 0)
        f = lambda X, Y, v=v: np.hypot(X - v.x, Y - v.y) - v.size / 2
        for fl in fields + [allcu]:
            add(fl, (v.x, v.y, v.x, v.y), f, own)
        add(holes, (v.x, v.y, v.x, v.y), lambda X, Y, v=v: np.hypot(X - v.x, Y - v.y) - v.drill / 2, own)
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
    zone.tofile(os.path.join(workdir, "zone.bin"))
    write_classes(job, classes, workdir)
    write_delays(job, classes, workdir, log)
    write_nets(job, g, classes, workdir, log)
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


def write_nets(job, g, classes, wd, log=print):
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
            for p in r.pads:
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
        if r.is_pair and len(launch_sides) == 2 and all(len(x[0]) == 1 for x in launch_sides):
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
    with open(os.path.join(wd, "nets.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
