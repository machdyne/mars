"""Return-path stitching: vias and decoupling capacitors next to layer changes.

When a signal changes layer, its return current changes reference plane.

* Same plane net on both sides (e.g. GND above and GND below): a via of that
  net close to the signal via carries the return current. ``stitch`` places
  one within ``stitch_distance`` where none exists.
* Different nets (e.g. GND and VDDQ): the return current crosses through a
  decoupling capacitor between the two nets. ``stitch`` places 0402
  capacitors, each with a via per pad, so that every such layer change has
  one within ``cap_distance``. Each cap covers as many changes as it can.

Every placement is checked against all copper on every layer it touches
(clearances from the job's classes, hole rules, board edge). Changes that
cannot be served are reported. Fill the zones again in KiCad afterwards.

    python3 -m mars stitch JOB BOARD -o OUT [--no-caps]
"""

import math
import uuid

from shapely.geometry import LineString, Point, box
from shapely.strtree import STRtree

from .board import Board, Track, Via
from .si import SI
from .sexpr import Sym


class Placer:
    def __init__(self, job, b, clearance):
        self.job, self.b = job, b
        self.base_clr = clearance
        self.cls_of = {n: r.cls for r in job.rnets for n in r.nets}
        self.objs = {ly: [] for ly in b.copper}
        for p in b.pads:
            for ly in p.layers:
                self.objs[ly].append((p.geom, p.net))
        for t in b.tracks:
            self.objs[t.layer].append((t.geom().buffer(t.width / 2, 8), t.net))
        self.holes = [(Point(v.x, v.y).buffer(v.drill / 2, 16), v.net) for v in b.vias] + \
                     [(Point(p.x, p.y).buffer(p.drill / 2, 16), p.net) for p in b.pads if p.drill > 0]
        for v in b.vias:
            g = Point(v.x, v.y).buffer(v.size / 2, 16)
            for ly in b.copper:
                self.objs[ly].append((g, v.net))
        self.rebuild()

    def rebuild(self):
        self.trees = {ly: STRtree([o[0] for o in lst]) if lst else None for ly, lst in self.objs.items()}
        self.htree = STRtree([h[0] for h in self.holes]) if self.holes else None

    def need(self, net):
        c = self.cls_of.get(net)
        return max(self.base_clr, c.clearance if c else 0.0)

    def free(self, layer, geom, net):
        t = self.trees.get(layer)
        if t is None:
            return True
        for i in t.query(geom.buffer(0.5)):
            g, n = self.objs[layer][i]
            if n == net and n:
                continue
            if geom.distance(g) < self.need(n) - 1e-4:
                return False
        return True

    def via_ok(self, x, y, size, drill, net):
        g = Point(x, y).buffer(size / 2, 16)
        if self.b.outline is not None and g.distance(self.b.outline.exterior) < self.job.edge_clearance:
            return False
        if self.b.outline is not None and not self.b.outline.contains(Point(x, y)):
            return False
        for ly in self.b.copper:
            if not self.free(ly, g, net):
                return False
        h = Point(x, y).buffer(drill / 2, 16)
        if self.htree is not None:
            for i in self.htree.query(h.buffer(1.0)):
                hg, hn = self.holes[i]
                if h.distance(hg) < self.job.hole_clearance - 1e-4:
                    return False
        # copper of other nets to this hole
        for ly in self.b.copper:
            t = self.trees.get(ly)
            if t is None:
                continue
            for i in t.query(h.buffer(self.job.hole_copper + 0.1)):
                g2, n2 = self.objs[ly][i]
                if n2 != net and h.distance(g2) < self.job.hole_copper - 1e-4:
                    return False
        return True

    def add_via(self, x, y, size, drill, net):
        g = Point(x, y).buffer(size / 2, 16)
        for ly in self.b.copper:
            self.objs[ly].append((g, net))
        self.holes.append((Point(x, y).buffer(drill / 2, 16), net))

    def add_geom(self, layer, g, net):
        self.objs[layer].append((g, net))


def stitch(job, board_path, out_path, caps=True, log=print, via=(0.45, 0.2), fills=None):
    """``fills``: optional copy of the same board with zones filled (if ``board_path`` has none)."""
    b = Board(board_path)
    si = SI(job, Board(fills) if fills else b)
    victims = {n for r in job.rnets for n in r.nets}
    cov, bad = si.return_paths(victims)
    if cov is None:
        raise RuntimeError("zones are not filled in %s; fill them in KiCad (or with pcbnew) and save first" % board_path)
    # a stitching via keeps what the job's own vias keep from tracks and from each other
    clr = max(float(job.raw.get("si", {}).get("stitch_clearance", 0.15)), job.via_track_clearance, job.via_clearance)
    pl = Placer(job, b, clr)
    vs, vd = via
    same = [x for x in bad if x[5][0] == "via"]
    diff = [x for x in bad if x[5][0] == "cap"]
    added_v = 0
    left = []
    for net, x, y, lc, need, kind in same:
        gnd = kind[1]
        # nearby candidates on rings, nearest first
        done = False
        r = 0.55
        while r <= si.stitch_d + 1e-9 and not done:
            n = max(12, int(2 * math.pi * r / 0.15))
            for k in range(n):
                a = 2 * math.pi * k / n
                px, py = x + r * math.cos(a), y + r * math.sin(a)
                if pl.via_ok(px, py, vs, vd, gnd):
                    b.add_via(Via(gnd, round(px, 4), round(py, 4), vs, vd))
                    pl.add_via(px, py, vs, vd, gnd)
                    pl.rebuild()
                    added_v += 1
                    done = True
                    break
            r += 0.05
        if not done:
            left.append((net, x, y, lc, need, kind))
    log("stitching vias: %d placed, %d changes without room within %.1f mm" % (added_v, len(left), si.stitch_d))
    added_c = 0
    if caps and diff:
        dmax = si.cap_d
        todo = list(diff)
        ncap = 0
        while todo:
            # candidate centres around the remaining changes
            best = None
            seen = set()
            for (net, x, y, lc, need, kind) in todo:
                pair = kind[1]
                for dx in [i * 0.5 for i in range(-8, 9)]:
                    for dy in [i * 0.5 for i in range(-8, 9)]:
                        cx, cy = round(x + dx, 2), round(y + dy, 2)
                        if (cx, cy, pair) in seen:
                            continue
                        seen.add((cx, cy, pair))
                        cover = [t for t in todo if t[5][1] == pair and math.hypot(t[1] - cx, t[2] - cy) <= dmax - 0.5]
                        if not cover or (best and len(cover) <= len(best[3])):
                            continue
                        place = _try_cap(pl, b, cx, cy, pair, vs, vd)
                        if place:
                            best = (cx, cy, place, cover, pair)
            if best is None:
                left += todo
                break
            cx, cy, place, cover, pair = best
            ncap += 1
            _commit_cap(pl, b, place, pair, vs, vd, "CS%d" % ncap)
            pl.rebuild()
            added_c += 1
            todo = [t for t in todo if t not in cover]
        log("stitching capacitors: %d placed" % added_c)
    else:
        left += diff
    b.save(out_path)
    return dict(vias=added_v, caps=added_c, left=left)


# 0402: pads 0.56 x 0.62 at +/-0.48; a via 0.65 mm beyond each pad end along the axis
PAD = (0.56, 0.62)
PX = 0.48


def _cap_geoms(cx, cy, ang, vs):
    c, s_ = math.cos(ang), math.sin(ang)
    out = []
    for side in (-1, 1):
        px, py = cx + side * PX * c, cy + side * PX * s_
        vx, vy = cx + side * (PX + 0.28 + 0.1 + vs / 2) * c, cy + side * (PX + 0.28 + 0.1 + vs / 2) * s_
        pad = box(-PAD[0] / 2, -PAD[1] / 2, PAD[0] / 2, PAD[1] / 2)
        from shapely import affinity
        pad = affinity.translate(affinity.rotate(pad, math.degrees(ang), origin=(0, 0)), px, py)
        out.append(((px, py), pad, (vx, vy)))
    return out


def _try_cap(pl, b, cx, cy, pair, vs, vd):
    for layer in ("B.Cu", "F.Cu"):
        for ang in (0.0, math.pi / 2):
            gs = _cap_geoms(cx, cy, ang, vs)
            ok = True
            for k, ((px, py), pad, (vx, vy)) in enumerate(gs):
                net = pair[k]
                lnk = LineString([(px, py), (vx, vy)]).buffer(0.15, 8)
                if not pl.free(layer, pad.union(lnk), net) or not pl.via_ok(vx, vy, vs, vd, net):
                    ok = False
                    break
            if ok:
                # the two pads must also clear each other's nets (they do by construction)
                return (layer, ang, gs)
    return None


def _commit_cap(pl, b, place, pair, vs, vd, ref):
    layer, ang, gs = place
    for k, ((px, py), pad, (vx, vy)) in enumerate(gs):
        net = pair[k]
        b.add_via(Via(net, round(vx, 4), round(vy, 4), vs, vd))
        b.add_track(Track(net, layer, 0.3, (round(px, 4), round(py, 4)), (round(vx, 4), round(vy, 4))))
        pl.add_via(vx, vy, vs, vd, net)
        pl.add_geom(layer, pad.union(LineString([(px, py), (vx, vy)]).buffer(0.15, 8)), net)
    cx = (gs[0][0][0] + gs[1][0][0]) / 2
    cy = (gs[0][0][1] + gs[1][0][1]) / 2
    _add_cap_footprint(b, ref, cx, cy, math.degrees(ang), layer, pair)


def _add_cap_footprint(b, ref, x, y, rot, layer, nets):
    """Append a minimal 0402 capacitor footprint (value 100nF) to the board."""
    k8 = isinstance(b.version, int) and b.version >= 20231014
    uid = lambda: [Sym("uuid" if k8 else "tstamp"), str(uuid.uuid4())]
    side = "F" if layer == "F.Cu" else "B"
    # KiCad stores pad angles absolute; footprint angle is the placement rotation
    ang = rot
    fp = [Sym("footprint"), "mars:C_0402_stitch", [Sym("layer"), layer], uid(), [Sym("at"), round(x, 4), round(y, 4), ang]]
    if k8:
        fp += [[Sym("property"), "Reference", ref, [Sym("at"), 0, -1, ang], [Sym("layer"), "%s.Fab" % side], uid(),
                [Sym("effects"), [Sym("font"), [Sym("size"), 1.0, 1.0], [Sym("thickness"), 0.15]]]],
               [Sym("property"), "Value", "100nF", [Sym("at"), 0, 1, ang], [Sym("layer"), "%s.Fab" % side], uid(),
                [Sym("effects"), [Sym("font"), [Sym("size"), 1.0, 1.0], [Sym("thickness"), 0.15]]]]]
    else:
        fp += [[Sym("fp_text"), Sym("reference"), ref, [Sym("at"), 0, -1, ang], [Sym("layer"), "%s.Fab" % side], uid(),
                [Sym("effects"), [Sym("font"), [Sym("size"), 1.0, 1.0], [Sym("thickness"), 0.15]]]],
               [Sym("fp_text"), Sym("value"), "100nF", [Sym("at"), 0, 1, ang], [Sym("layer"), "%s.Fab" % side], uid(),
                [Sym("effects"), [Sym("font"), [Sym("size"), 1.0, 1.0], [Sym("thickness"), 0.15]]]]]
    fp.append([Sym("attr"), Sym("smd")])
    for num, sx, net in (("1", -PX, nets[0]), ("2", PX, nets[1])):
        fp.append([Sym("pad"), num, Sym("smd"), Sym("roundrect"), [Sym("at"), sx, 0, ang], [Sym("size"), PAD[0], PAD[1]],
                   [Sym("layers"), "%s.Cu" % side, "%s.Paste" % side, "%s.Mask" % side],
                   [Sym("roundrect_rratio"), 0.25], _pad_net(b, net), uid()])
    b.tree.append(fp)


def _pad_net(b, net):
    """Pads carry the net code and name (KiCad 7/8) or just the name (later formats)."""
    if b.numeric_nets:
        return [Sym("net"), b.code_by_net[net], net]
    return [Sym("net"), net]
