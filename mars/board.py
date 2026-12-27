"""Read the parts of a ``.kicad_pcb`` the router needs, and write tracks back.

Supported: KiCad 7, 8 and 9 board files (numeric or named net references).
Geometry is in millimetres with KiCad's axes (y grows downwards).
"""

import math
import uuid as _uuid
from dataclasses import dataclass, field

import shapely
from shapely.geometry import LineString, Point, Polygon, box
from shapely import affinity
from shapely.ops import polygonize, unary_union

from .sexpr import Sym, loads, dumps, find, get, val


@dataclass
class Pad:
    ref: str
    number: str
    net: str
    x: float
    y: float
    angle: float
    shape: str
    w: float
    h: float
    layers: list            # copper layer names
    drill: float = 0.0
    geom: object = None     # shapely geometry (absolute)
    smd: bool = True


@dataclass
class Footprint:
    ref: str
    x: float
    y: float
    angle: float
    layer: str
    pads: list = field(default_factory=list)
    courtyard: object = None   # shapely polygon (absolute) or None


@dataclass
class Track:
    net: str
    layer: str
    width: float
    a: tuple
    b: tuple
    mid: tuple = None      # arcs only

    @property
    def is_arc(self):
        return self.mid is not None

    def geom(self):
        if self.mid is None:
            return LineString([self.a, self.b])
        return LineString(arc_points(self.a, self.mid, self.b))

    def length(self):
        if self.mid is None:
            return math.dist(self.a, self.b)
        return arc_length(self.a, self.mid, self.b)


@dataclass
class Via:
    net: str
    x: float
    y: float
    size: float
    drill: float
    layers: tuple = ("F.Cu", "B.Cu")


@dataclass
class RuleArea:
    layers: list
    geom: object
    no_tracks: bool
    no_vias: bool


def _uid():
    return str(_uuid.uuid4())


# ---------------------------------------------------------------- arc helpers
def arc_centre(a, m, b):
    ax, ay = a; bx, by = m; cx, cy = b
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return None
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    return ux, uy


def arc_sweep(a, m, b):
    """Return (centre, radius, start angle, signed sweep) of the arc a->m->b."""
    c = arc_centre(a, m, b)
    if c is None:
        return None
    r = math.dist(c, a)
    a0 = math.atan2(a[1] - c[1], a[0] - c[0])
    am = math.atan2(m[1] - c[1], m[0] - c[0])
    a1 = math.atan2(b[1] - c[1], b[0] - c[0])
    s1 = (am - a0) % (2 * math.pi)
    s2 = (a1 - a0) % (2 * math.pi)
    sweep = s2 if s1 <= s2 else s2 - 2 * math.pi
    return c, r, a0, sweep


def arc_length(a, m, b):
    s = arc_sweep(a, m, b)
    if s is None:
        return math.dist(a, m) + math.dist(m, b)
    return abs(s[1] * s[3])


def arc_points(a, m, b, n=None):
    s = arc_sweep(a, m, b)
    if s is None:
        return [a, m, b]
    c, r, a0, sw = s
    if n is None:
        n = max(8, int(abs(sw) / (math.pi / 32)) + 1)
    return [(c[0] + r * math.cos(a0 + sw * k / n), c[1] + r * math.sin(a0 + sw * k / n)) for k in range(n + 1)]


# ---------------------------------------------------------------- board
class Board:
    def __init__(self, path):
        self.path = path
        self.tree = loads(open(path, encoding="utf-8").read())
        if self.tree[0] != "kicad_pcb":
            raise ValueError("%s is not a KiCad board" % path)
        self.version = val(self.tree, "version", default=0)
        self._layers()
        self._nets()
        self.footprints = [self._footprint(fp) for fp in find(self.tree, "footprint")]
        self.pads = [p for fp in self.footprints for p in fp.pads]
        self.tracks = [self._track(n) for n in find(self.tree, "segment") + find(self.tree, "arc")]
        self.vias = [self._via(n) for n in find(self.tree, "via")]
        self.outline = self._outline()
        self.rule_areas, self.zones = self._zones()
        st = get(get(self.tree, "setup") or [], "stackup")
        self.has_stackup = st is not None

    # -- layers and nets
    def _layers(self):
        self.copper = []
        for ly in get(self.tree, "layers")[1:]:
            nm = str(ly[1])
            if nm.endswith(".Cu"):
                self.copper.append(nm)
        # KiCad orders copper F.Cu, In1.Cu.., B.Cu in the layer table by ordinal; keep stack order
        def order(n):
            if n == "F.Cu":
                return 0
            if n == "B.Cu":
                return 10 ** 6
            return int(n[2:-3])
        self.copper.sort(key=order)

    def _nets(self):
        self.net_by_code = {}
        for n in find(self.tree, "net"):
            if len(n) >= 3:
                self.net_by_code[n[1]] = n[2]
        self.numeric_nets = bool(self.net_by_code)
        self.code_by_net = {v: k for k, v in self.net_by_code.items()}

    def net_of(self, node):
        n = get(node, "net")
        if n is None or len(n) < 2:
            return ""
        if isinstance(n[1], int):
            return self.net_by_code.get(n[1], "")
        return str(n[1])

    def layer_list(self, names):
        out = []
        for nm in names:
            nm = str(nm)
            if nm == "*.Cu":
                out += self.copper
            elif nm == "F&B.Cu":
                out += ["F.Cu", "B.Cu"]
            elif nm.endswith(".Cu") and nm in self.copper:
                out.append(nm)
        return list(dict.fromkeys(out))

    # -- footprints and pads
    def _footprint(self, node):
        at = get(node, "at")
        fx, fy = float(at[1]), float(at[2])
        fa = float(at[3]) if len(at) > 3 else 0.0
        ref = ""
        for p in find(node, "property"):
            if p[1] == "Reference":
                ref = str(p[2])
        for t in find(node, "fp_text"):
            if t[1] == "reference" and not ref:
                ref = str(t[2])
        fp = Footprint(ref, fx, fy, fa, str(val(node, "layer", default="F.Cu")))
        r = math.radians(fa)
        cr, sr = math.cos(r), math.sin(r)
        to_abs = lambda px, py: (fx + px * cr + py * sr, fy - px * sr + py * cr)
        for pn in find(node, "pad"):
            fp.pads.append(self._pad(pn, fp, to_abs))
        pts = []
        for g in find(node, "fp_line") + find(node, "fp_rect") + find(node, "fp_poly") + find(node, "fp_circle"):
            ly = str(val(g, "layer", default=""))
            if ly not in ("F.CrtYd", "B.CrtYd"):
                continue
            if g[0] == "fp_rect":
                (x0, y0), (x1, y1) = _xy(g, "start"), _xy(g, "end")
                pts += [to_abs(x0, y0), to_abs(x1, y0), to_abs(x1, y1), to_abs(x0, y1)]
                continue
            if g[0] == "fp_circle":
                c, e = _xy(g, "center"), _xy(g, "end")
                rr = math.dist(c, e)
                pts += [to_abs(c[0] + rr * math.cos(a), c[1] + rr * math.sin(a)) for a in
                        [k * math.pi / 8 for k in range(16)]]
                continue
            for k in ("start", "end"):
                v = get(g, k)
                if v:
                    pts.append(to_abs(float(v[1]), float(v[2])))
            pl = get(g, "pts")
            if pl:
                pts += [to_abs(float(q[1]), float(q[2])) for q in find(pl, "xy")]
        if len(pts) >= 3:
            fp.courtyard = shapely.MultiPoint(pts).convex_hull
        return fp

    def _pad(self, pn, fp, to_abs):
        num = str(pn[1])
        kind = str(pn[2])
        shape = str(pn[3]) if len(pn) > 3 else "rect"
        at = get(pn, "at")
        px, py = float(at[1]), float(at[2])
        ang = float(at[3]) if len(at) > 3 else fp.angle
        cx, cy = to_abs(px, py)
        sz = get(pn, "size")
        w, h = float(sz[1]), float(sz[2])
        dr = get(pn, "drill")
        drill = 0.0
        if dr is not None:
            nums = [x for x in dr[1:] if isinstance(x, (int, float))]
            drill = float(min(nums)) if nums else 0.0
        lys = get(pn, "layers")
        layers = self.layer_list(lys[1:] if lys else [])
        if kind in ("thru_hole", "np_thru_hole") and not layers:
            layers = list(self.copper)
        rr = val(pn, "roundrect_rratio", default=0.25)
        g = pad_shape(shape, w, h, rr)
        if shape == "custom":
            prims = get(pn, "primitives")
            parts = [g]
            for gp in (find(prims, "gr_poly") if prims else []):
                pl = get(gp, "pts")
                xy = [(float(q[1]), float(q[2])) for q in find(pl, "xy")]
                if len(xy) >= 3:
                    wd = float(val(gp, "width", default=0) or 0)
                    parts.append(Polygon(xy).buffer(wd / 2))
            g = unary_union(parts)
        g = affinity.translate(affinity.rotate(g, -ang, origin=(0, 0)), cx, cy)
        return Pad(fp.ref, num, self.net_of(pn), cx, cy, ang, shape, w, h, layers, drill, g,
                   smd=(kind == "smd"))

    # -- tracks and vias
    def _track(self, n):
        a = (float(get(n, "start")[1]), float(get(n, "start")[2]))
        b = (float(get(n, "end")[1]), float(get(n, "end")[2]))
        m = get(n, "mid")
        mid = (float(m[1]), float(m[2])) if m else None
        return Track(self.net_of(n), str(val(n, "layer")), float(val(n, "width")), a, b, mid)

    def _via(self, n):
        at = get(n, "at")
        ly = get(n, "layers")
        return Via(self.net_of(n), float(at[1]), float(at[2]), float(val(n, "size")),
                   float(val(n, "drill", default=0.3)),
                   tuple(str(x) for x in ly[1:]) if ly else ("F.Cu", "B.Cu"))

    # -- outline
    def _outline(self):
        lines = []
        for g in find(self.tree, "gr_line") + find(self.tree, "gr_arc") + find(self.tree, "gr_rect") \
                + find(self.tree, "gr_poly") + find(self.tree, "gr_circle"):
            if str(val(g, "layer", default="")) != "Edge.Cuts":
                continue
            kind = g[0]
            if kind == "gr_line":
                lines.append(LineString([_xy(g, "start"), _xy(g, "end")]))
            elif kind == "gr_arc":
                lines.append(LineString(arc_points(_xy(g, "start"), _xy(g, "mid"), _xy(g, "end"))))
            elif kind == "gr_rect":
                (x0, y0), (x1, y1) = _xy(g, "start"), _xy(g, "end")
                lines.append(box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)).exterior)
            elif kind == "gr_circle":
                c, e = _xy(g, "center"), _xy(g, "end")
                lines.append(Point(c).buffer(math.dist(c, e), 64).exterior)
            elif kind == "gr_poly":
                xy = [(float(q[1]), float(q[2])) for q in find(get(g, "pts"), "xy")]
                lines.append(LineString(xy + xy[:1]))
        if not lines:
            return None
        polys = list(polygonize(unary_union([shapely.set_precision(l, 1e-6) for l in lines])))
        if not polys:
            return None
        polys.sort(key=lambda p: -p.area)
        outer = polys[0]
        holes = [p for p in polys[1:] if outer.contains(p)]
        return outer.difference(unary_union(holes)) if holes else outer

    # -- zones: rule areas (keep-outs) and copper zones
    def _zones(self):
        areas, zones = [], []
        for z in find(self.tree, "zone"):
            pg = get(z, "polygon")
            if pg is None:
                continue
            xy = [(float(q[1]), float(q[2])) for q in find(get(pg, "pts"), "xy")]
            if len(xy) < 3:
                continue
            geom = Polygon(xy)
            lys = get(z, "layers") or get(z, "layer")
            layers = self.layer_list(lys[1:]) if lys else []
            ko = get(z, "keepout")
            if ko is not None:
                areas.append(RuleArea(layers, geom, val(ko, "tracks") == "not_allowed",
                                      val(ko, "vias") == "not_allowed"))
            else:
                zones.append((self.net_of(z), layers, geom))
        return areas, zones

    # ---------------------------------------------------------------- writing
    def _netref(self, net):
        if self.numeric_nets:
            if net not in self.code_by_net:
                raise KeyError("net %r is not in the board's net table" % net)
            return [Sym("net"), self.code_by_net[net]]
        return [Sym("net"), net]

    def remove_tracks(self, nets):
        nets = set(nets)
        keep = []
        for c in self.tree:
            if isinstance(c, list) and c and c[0] in ("segment", "arc", "via") and self.net_of(c) in nets:
                continue
            keep.append(c)
        self.tree[:] = keep
        self.tracks = [t for t in self.tracks if t.net not in nets]
        self.vias = [v for v in self.vias if v.net not in nets]

    def _uidnode(self):
        # KiCad 7 files use (tstamp ...), KiCad 8 and later (uuid ...)
        key = "uuid" if (isinstance(self.version, int) and self.version >= 20231014) else "tstamp"
        return [Sym(key), _uid()]

    def add_track(self, t):
        r = lambda v: round(v, 6)
        if t.mid is None:
            node = [Sym("segment"), [Sym("start"), r(t.a[0]), r(t.a[1])], [Sym("end"), r(t.b[0]), r(t.b[1])]]
        else:
            node = [Sym("arc"), [Sym("start"), r(t.a[0]), r(t.a[1])], [Sym("mid"), r(t.mid[0]), r(t.mid[1])],
                    [Sym("end"), r(t.b[0]), r(t.b[1])]]
        node += [[Sym("width"), r(t.width)], [Sym("layer"), t.layer], self._netref(t.net), self._uidnode()]
        self.tree.append(node)
        self.tracks.append(t)

    def add_via(self, v):
        r = lambda x: round(x, 6)
        node = [Sym("via"), [Sym("at"), r(v.x), r(v.y)], [Sym("size"), r(v.size)], [Sym("drill"), r(v.drill)],
                [Sym("layers")] + [str(x) for x in v.layers], self._netref(v.net), self._uidnode()]
        self.tree.append(node)
        self.vias.append(v)

    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            f.write(dumps(self.tree) + "\n")


def _xy(node, key):
    v = get(node, key)
    return (float(v[1]), float(v[2]))


def pad_shape(shape, w, h, rratio=0.25):
    if shape == "circle":
        return Point(0, 0).buffer(w / 2, 32)
    if shape == "oval":
        r = min(w, h) / 2
        ex, ey = max(w / 2 - r, 0), max(h / 2 - r, 0)
        return LineString([(-ex, -ey), (ex, ey)]).buffer(r, 16) if (ex or ey) else Point(0, 0).buffer(r, 32)
    if shape == "roundrect":
        r = min(w, h) * float(rratio)
        if r <= 1e-6:
            return box(-w / 2, -h / 2, w / 2, h / 2)
        return box(-w / 2 + r, -h / 2 + r, w / 2 - r, h / 2 - r).buffer(r, 8)
    return box(-w / 2, -h / 2, w / 2, h / 2)
