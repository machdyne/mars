"""Bundle planning: one corridor per bus group, before any net is routed.

A length group with ``bundle = true`` is routed as a ribbon: first its corridor, a path as wide
as all its members side by side, is planned on a coarse grid, together with the other bundles'
(they negotiate until they no longer overlap). Then the members are routed one by one in the core
with a cost for leaving their own corridor and a higher cost for entering another bundle's. Near
the footprints the members start and end at (their courtyards, widened by ``breakout``), every
net is free: that is where they fan out of the ribbon.

The corridors go to the core as corridor.bin (one byte per routing cell: the bundle number,
255 for breakout areas, 0 for none) and bundles.txt (which routing object belongs to which bundle).
"""

import collections
import math
import os

import cv2
import numpy as np
from shapely.ops import unary_union

COARSE = 0.25          # mm per planning cell


def _pads_of(r):
    out = []
    for t in r.pads:
        if isinstance(t, (tuple, list)):
            out.extend(t)
        else:
            out.append(t)
    return out


class Bundle:
    def __init__(self, gi, gr, objs, width, layers, ends):
        self.gi, self.gr, self.objs, self.width, self.layers, self.ends = gi, gr, objs, width, layers, ends
        self.path = None          # (layer index, [(i, j) coarse cells])
        self.layer = None


def plan(job, g, wd, log=print):
    """Plan corridors for bundle groups; write corridor.bin and bundles.txt. Returns the bundles."""
    groups = [(gi, gr) for gi, gr in enumerate(job.groups) if getattr(gr, "bundle", False)]
    if not groups:
        return []
    L = job.layers
    lidx = {n: i for i, n in enumerate(L)}
    byid = {r.id: r for r in job.rnets}
    b = job.board

    # coarse planning grid over the routing area
    f = max(1, int(round(COARSE / g.res)))
    cr = g.res * f
    cnx, cny = (g.nx + f - 1) // f, (g.ny + f - 1) // f

    def cij(x, y):
        return int(round((x - g.x0) / cr)), int(round((y - g.y0) / cr))

    def poly_px(poly):
        return [np.array([[(x - g.x0) / cr, (y - g.y0) / cr] for x, y in q.exterior.coords], np.float32).round().astype(np.int32)
                for q in getattr(poly, "geoms", [poly])]

    routed = {n for r in job.rnets for n in r.nets}
    # copper the corridors must keep away from: everything that is not a routed net's pad
    obst = np.zeros((len(L), cny, cnx), np.uint8)
    for p in b.pads:
        if p.net in routed:
            continue
        for ly in p.layers:
            if ly in lidx:
                cv2.fillPoly(obst[lidx[ly]], poly_px(p.geom.buffer(0.1)), 1)
    keep_nets = set()
    if not getattr(job, "clear_existing", True):
        keep_nets = routed
    for t in b.tracks:
        if t.layer in lidx and (t.net not in routed or t.net in keep_nets):
            cv2.fillPoly(obst[lidx[t.layer]], poly_px(t.geom().buffer(t.width / 2 + 0.1)), 1)
    for v in b.vias:
        if v.net not in routed:
            for l in range(len(L)):
                cv2.circle(obst[l], cij(v.x, v.y), max(1, int(math.ceil((v.size / 2 + 0.1) / cr))), 1, -1)
    if b.outline is not None:
        inside = np.zeros((cny, cnx), np.uint8)
        cv2.fillPoly(inside, poly_px(b.outline.buffer(-0.5)), 1)
        obst |= (inside == 0)[None].astype(np.uint8)

    # bundles: members, the two footprints they run between, width
    bundles = []
    for gi, gr in groups:
        objs = [byid[m] for m in gr.members if m in byid]
        refs = collections.Counter()
        for r in objs:
            for t in r.pads:
                q = t[0] if isinstance(t, (tuple, list)) else t
                refs[q.ref] += 1
        two = [ref for ref, _ in refs.most_common(2)]
        if len(two) < 2:
            log("  bundle %s: members do not run between two footprints; no corridor" % gr.name)
            continue
        width = 0.0
        lays = None
        for r in objs:
            c = r.cls
            sp = max(c.clearance, max([job.spacing(c, r2.cls) for r2 in objs] + [0.0]))
            width += (c.pitch + c.width + sp) if r.is_pair else (c.width + sp)
            ls = set(c.layers)
            lays = ls if lays is None else lays | ls
        ends = []
        for ref in two:
            fp = next((fp for fp in b.footprints if fp.ref == ref), None)
            pts = [(q.x, q.y) for r in objs for q in _pads_of(r) if q.ref == ref]
            cx = sum(x for x, _ in pts) / len(pts)
            cy = sum(y for _, y in pts) / len(pts)
            # where this bundle's members fan out: around their own pads on that footprint
            region = unary_union([q.geom for r in objs for q in _pads_of(r) if q.ref == ref]).convex_hull
            ends.append((ref, (cx, cy), region))
        # the corridor spans all the bundle's layers: the members share its width between them
        nl_ = max(1, len(lays or []))
        bundles.append(Bundle(gi, gr, objs, width / nl_ * float(job.raw.get("corridor_scale", 2.0)), sorted(lays or []), ends))

    brk = float(job.raw.get("breakout", 1.5))
    free = np.zeros((cny, cnx), np.uint8)
    end_masks = []
    for bd in bundles:
        ms = []
        for ref, c, region in bd.ends:
            m = np.zeros((cny, cnx), np.uint8)
            cv2.fillPoly(m, poly_px(region.buffer(brk)), 1)
            free |= m
            ms.append(m)
        end_masks.append(ms)

    # negotiated corridor planning (PathFinder on the coarse grid, one layer per corridor)
    from skimage.graph import MCP_Geometric
    hist = np.zeros((len(L), cny, cnx), np.float32)
    occ = np.zeros((len(bundles), len(L), cny, cnx), np.uint8)
    pres = 0.5
    halfw = [int(math.ceil(bd.width / 2 / cr)) for bd in bundles]
    # where a corridor of half-width hw may run: away from obstacles, or anywhere in breakout areas
    dist = [cv2.distanceTransform((1 - obst[l]).astype(np.uint8), cv2.DIST_L2, 5) for l in range(len(L))]
    for it in range(40):
        total = occ.sum(axis=0)
        for k, bd in enumerate(bundles):
            others = total - occ[k]
            best = None
            for l in [-1]:
                # corridors are guidance: they may squeeze past obstacles (narrow costs more),
                # but not run through them
                dl = np.max([dist[x] for x in bd.layers], axis=0)        # the most open of its layers
                legal = (dl >= 2) | (free > 0)
                narrow = (dl < halfw[k]) & (free == 0)
                cost = (1.0 + 3.0 * narrow + hist[0] + pres * others[0] * 4.0).astype(np.float64)
                cost[~legal] = 1e6
                sa = np.argwhere(end_masks[k][0] & legal)
                sb = np.argwhere(end_masks[k][1] & legal)
                if not len(sa) or not len(sb):
                    continue
                m = MCP_Geometric(cost)
                cum, _ = m.find_costs([tuple(x) for x in sa], [tuple(x) for x in sb], find_all_ends=False)
                tc = min(cum[tuple(x)] for x in sb)
                if not np.isfinite(tc) or tc >= 1e6:
                    continue
                end = min(sb, key=lambda x: cum[tuple(x)])
                tr = m.traceback(tuple(end))
                if best is None or tc < best[0]:
                    best = (tc, l, tr)
            occ[k] = 0
            if best is None:
                bd.path = None
                continue
            _, l, tr = best
            bd.layer = l
            bd.path = (l, tr)
            pts = np.array([[c_[1], c_[0]] for c_ in tr], np.int32)
            cv2.polylines(occ[k][0], [pts], False, 1, 2 * halfw[k] + 1)
            occ[k][0][free > 0] = 0
            total = occ.sum(axis=0)
        over = (occ.sum(axis=0) > 1)
        n_over = int(over.sum())
        if n_over == 0:
            break
        hist[0] += over[0] * 0.5
        pres *= 1.6
    log("  bundles: %d corridors planned in %d rounds, %d overlapping planning cells" % (
        sum(bd.path is not None for bd in bundles), it + 1, n_over))
    for bd in bundles:
        if bd.path:
            log("    %s: width %.2f mm on %s, %d members" % (bd.gr.name, bd.width, "/".join(L[x] for x in bd.layers), len(bd.objs)))
        else:
            log("    %s: no corridor found" % bd.gr.name)

    # corridor map at routing resolution
    cmap = np.zeros((len(L), g.ny, g.nx), np.uint8)
    for k, bd in enumerate(bundles):
        if not bd.path:
            continue
        l, tr = bd.path
        m = np.zeros((cny, cnx), np.uint8)
        pts = np.array([[c_[1], c_[0]] for c_ in tr], np.int32)
        cv2.polylines(m, [pts], False, 1, 2 * halfw[k] + 1)
        fine = cv2.resize(m, (cnx * f, cny * f), interpolation=cv2.INTER_NEAREST)[:g.ny, :g.nx]
        for x in bd.layers:
            cmap[x][(fine > 0) & (cmap[x] == 0)] = k + 1
    fine_free = cv2.resize(free, (cnx * f, cny * f), interpolation=cv2.INTER_NEAREST)[:g.ny, :g.nx] > 0
    cmap[:, fine_free] = 255
    cmap.tofile(os.path.join(wd, "corridor.bin"))
    with open(os.path.join(wd, "bundles.txt"), "w") as fh:
        fh.write("%d %.3f %.3f %.3f\n" % (len(bundles), job.raw.get("corridor_outside", 3.0),
                                         job.raw.get("corridor_other", 8.0), job.raw.get("corridor_nobundle", 2.0)))
        for k, bd in enumerate(bundles):
            if bd.path:
                for r in bd.objs:
                    fh.write("%d %d\n" % (r.id, k + 1))
    _picture(job, g, cmap, bundles, os.path.join(wd, "corridors.png"))
    return bundles


def _picture(job, g, cmap, bundles, fn):
    """A picture of the corridors per layer, for whoever wonders why nets went where they went."""
    pal = [(230, 25, 75), (60, 180, 75), (255, 225, 25), (0, 130, 200), (245, 130, 48), (145, 30, 180),
           (70, 240, 240), (240, 50, 230), (210, 245, 60), (250, 190, 212), (0, 128, 128), (220, 190, 255)]
    tiles = []
    s = max(1, int(round(0.1 / g.res)))
    for l in range(cmap.shape[0]):
        c = cmap[l][::s, ::s]
        img = np.full(c.shape + (3,), 24, np.uint8)
        img[c == 255] = (70, 70, 70)
        for k in range(len(bundles)):
            img[c == k + 1] = pal[k % len(pal)][::-1]
        cv2.putText(img, job.layers[l], (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (230, 230, 230), 2)
        tiles.append(img)
    cv2.imwrite(fn, np.concatenate(tiles, axis=1))
