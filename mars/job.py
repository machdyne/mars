"""Job file: which nets to route, with which rules, and how to match lengths.

See ``docs/job-format.md`` for the full reference. A job is a TOML file::

    board = "demo.kicad_pcb"
    output = "demo-routed.kicad_pcb"
    layers = ["F.Cu", "In2.Cu", "B.Cu"]
    grid = 0.05

    [class.data]
    nets = ['^/D\\d+$']
    width = 0.15
    clearance = 0.2

Rules not given in the job are taken from the board's ``.kicad_pro`` net
classes and ``.kicad_dru`` (subset, see :mod:`mars.rules`).
"""

import math
import os
import re
import tomllib
from dataclasses import dataclass, field

from shapely.geometry import box, Polygon

from . import rules as R
from .board import Board


@dataclass
class Zone:
    name: str
    geom: object


@dataclass
class RuleClass:
    name: str
    width: float
    clearance: float
    via_size: float
    via_drill: float
    layers: list                       # routing-layer indices
    via_cost: float = 1.0
    layer_cost: dict = field(default_factory=dict)   # routing-layer index -> cost factor
    pair: bool = False
    gap: float = 0.0
    pair_via_pitch: float = 0.0
    zones: dict = field(default_factory=dict)        # zone index -> (width, clearance)
    max_vias: int = 0                                # 0 = no limit (reported only)
    meander_gap: float = 0.0                         # edge gap between meander legs
    spacing_same: float = 0.0                        # spacing within one length group of this class
    spacing_other: float = 0.0                       # spacing between groups of this class
    parent: str = ""                                 # base class name for per-group subclasses
    rmax: float = 1.0                                # largest fillet radius when rounding
    layer_width: dict = field(default_factory=dict)  # layer name -> width accepted there by the check

    @property
    def pitch(self):
        return self.width + self.gap


@dataclass
class RNet:
    """One routing object: a single net, or a differential pair routed as its centreline."""
    id: int
    name: str
    cls: RuleClass
    nets: tuple                        # (net,) or (P, N)
    pads: list = field(default_factory=list)          # single: [Pad]; pair: [(padP, padN)] per end

    own_id: int = 0                    # static-copper owner (several objects of one net share it)
    gate: tuple = None                 # pair stub: (layer, x, y, (ux, uy)) where it meets its pair's trunk

    @property
    def owner(self):
        return self.own_id or self.id

    @property
    def is_pair(self):
        return len(self.nets) == 2


@dataclass
class Group:
    name: str
    members: list                      # RNet ids
    ref: int                           # RNet id or -1 (match to the longest)
    tolerance: float
    offset: float = 0.0
    unit: str = "mm"                   # "ps": tolerance/offset are delays
    fixed_ref: tuple = None            # reference nets not routed by the job (existing copper)
    fixed_value: float = None          # a fixed target (mm or ps) instead of a reference
    trim: bool = False                 # target "trim": the longest member that is not a long outlier
    bundle: bool = False               # route the members as a ribbon in a planned corridor
    between: tuple = None              # two footprint references: a fixed reference with more pads is measured between these


class JobError(Exception):
    pass


class Job:
    def __init__(self, path, board_override=None, only=None):
        self.path = os.path.abspath(path)
        self.dir = os.path.dirname(self.path)
        with open(path, "rb") as f:
            self.raw = tomllib.load(f)
        j = self.raw
        rel = lambda p: p if os.path.isabs(p) else os.path.join(self.dir, p)
        self.board_path = rel(board_override or j["board"])
        self.output = rel(j.get("output", os.path.splitext(self.board_path)[0] + "-mars.kicad_pcb"))
        self.board = Board(self.board_path)
        self.grid = float(j.get("grid", 0.05))
        self.layers = list(j.get("layers", self.board.copper))
        for ly in self.layers:
            if ly not in self.board.copper:
                raise JobError("routing layer %s is not a copper layer of the board" % ly)
        self.clear_existing = bool(j.get("clear_existing", True))
        rd = j.get("round", {})
        self.round = bool(rd.get("enabled", True))
        self.rmin = float(rd.get("rmin", 0.02))
        self.seed = int(j.get("seed", 1))
        self.iterations = int(j.get("iterations", 60))
        self.tune_passes = int(j.get("tune_passes", 4))
        # "plain": meanders after routing, only where there is free room; "negotiate": meanders after
        # routing may take room from other objects (at most soft_cells grid cells each), which are then
        # rerouted around them; "inline": length/delay targets are part of the negotiation itself
        self.tune_mode = j.get("tune_mode", "plain")
        self.soft_cells = int(j.get("soft_cells", 400))
        # inline lengths: change lengths only on a conflict-free state, or after this many passes without one (0: every pass)
        self.length_clean = int(j.get("length_clean", 0))
        # inline lengths: the router works to windows narrower by this fraction, so the finished copper
        # (arcs, fan-outs) still lands inside
        self.length_margin = float(j.get("length_margin", 0.0))
        # pairs as trunk + stubs: judge gates with both stubs laid together (not each ball's reach alone)
        self.gate_joint = bool(j.get("gate_joint", True))
        # added to every clearance between routed objects on the grid. Rounding corners cuts up to
        # about 0.01 mm off a clearance that is met exactly (the P and N stubs of a pair leave
        # their gate at exactly the pair gap). Not for jobs with vias in BGA pads: there a track
        # between two balls has no such margin to give.
        self.clearance_margin = float(j.get("clearance_margin", 0.0))
        self.reroute_iterations = int(j.get("reroute_iterations", 25))
        d = j.get("defaults", {})
        self.edge_clearance = float(d.get("edge_clearance", 0.3))
        self.hole_clearance = float(d.get("hole_to_hole", 0.25))
        self._hole_copper = d.get("hole_clearance")
        self.default_via = d.get("via", {})
        base = os.path.splitext(self.board_path)[0]
        self.project_classes, self.patterns = R.load_project(rel(j.get("project", base + ".kicad_pro")))
        # copper to hole (other nets): job, then the board setup in .kicad_pro, then KiCad's default
        pro_rules = R.project_rules(rel(j.get("project", base + ".kicad_pro")))
        self.hole_copper = float(self._hole_copper if self._hole_copper is not None
                                 else pro_rules.get("min_hole_clearance", 0.25))
        self.dru, self.dru_ignored = R.load_dru(rel(j.get("dru", base + ".kicad_dru")))
        self.zones = []
        self._zone_index = {}
        self.vias_in_pads = {}
        # P/N skew a pair may leave at its split ends (mm); the checker allows 1.0 by default
        self.pair_skew_max = float(j.get("pair_skew_max", 0.5))
        self.gate_band = tuple(float(v) for v in j.get("gate_band", (1.0, 0.5)))   # gates: at least [0] mm from the pair's balls, within [1] mm of the nearest spot that fits
        self.gate_reach = float(j.get("gate_reach", 3.0))                           # mm from the pair's balls
        self.stub_priority = float(j.get("stub_priority", 0.2))   # congestion weight of pair stubs (others make way)
        self.pair_priority = float(j.get("pair_priority", 1.0))   # < 1: pairs take the direct way, single nets make way
        self.pair_skew_limit = float(j.get("pair_skew_limit", 1.0))   # mm of P/N skew allowed on the finished board
        self.keep_nets = set()          # nets whose existing copper stays although they are routed (pair trunks)
        self.complete_nets = set()        # nets of `complete` classes (partly routed, finished by this job)
        self.pair_escape = {}
        for ref, opt in j.get("footprint", {}).items():
            self.vias_in_pads[ref] = opt.get("via_in_pad", "no")
            pe = opt.get("pair_escape", "split" if self.vias_in_pads[ref] == "centre" else "coupled")
            if pe not in ("split", "coupled", "stubs"):
                raise JobError("footprint %s: pair_escape must be \"split\", \"coupled\" or \"stubs\"" % ref)
            self.pair_escape[ref] = pe
        self.keepouts = []
        for k in j.get("keepout", []):
            self.keepouts.append(dict(geom=self._region(k), layers=k.get("layers", self.layers),
                                      tracks=k.get("tracks", True), vias=k.get("vias", True)))
        self.classes = {}
        self.rnets = []
        self._build_classes()
        self._build_nets()
        self.only = set(only) if only else None
        if self.only:
            # route only these objects (by name); everything else stays as it is on the board
            self.rnets = [r for r in self.rnets if r.name in self.only]
            self.by_name = {r.name: r for r in self.rnets}
        self.groups = self._build_groups()
        self._split_groups()
        # "hard": spacing rules are keep-outs; "soft": a cost for running inside the spacing band
        # (routes keep out where they can; mars check then measures the crosstalk that is left)
        self.spacing_mode = self.raw.get("spacing_mode", "hard")
        self.spacing_weight = float(self.raw.get("spacing_weight", 0.6))
        # [[fixed]]: existing copper of nets the job does not route, kept further away (e.g. pairs
        # routed in an earlier run): margin (mm) on top of the usual clearance
        self.fixed_margin = []
        for fx in self.raw.get("fixed", []):
            self.fixed_margin.append(([re.compile(p_) for p_ in _aslist(fx["nets"])], float(fx.get("margin", 0.1))))
        # reserve_vias: nets this job does not route whose pads will need a via in the pad later
        # (e.g. the other balls of a BGA when only its pairs are routed now): the routes keep clear
        # of a via of the default size at each such pad, on every layer
        self.reserve_vias = [re.compile(p_) for p_ in _aslist(self.raw.get("reserve_vias", []))]
        self.spacing_rules = {}
        for sp_ in self.raw.get("spacing", []):
            a, b = sp_["between"]
            self.spacing_rules[frozenset((a, b))] = float(sp_["gap"])
        from . import keep as _keep
        _keep.compute(self)            # copper of routed nets kept inside `keep` regions, and its cut ends
        a = j.get("area")
        if a:
            self.area = tuple(map(float, a))
        elif self.board.outline is not None:
            self.area = self.board.outline.bounds
        else:
            raise JobError("board has no Edge.Cuts outline; give 'area = [x0, y0, x1, y1]' in the job")

    # ---------------------------------------------------------------- regions
    def _region(self, spec):
        if "rect" in spec:
            x0, y0, x1, y1 = spec["rect"]
            return box(min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
        if "polygon" in spec:
            return Polygon(spec["polygon"])
        if "courtyard" in spec:
            return self._courtyard(spec["courtyard"])
        raise JobError("region needs rect, polygon or courtyard: %r" % spec)

    def _courtyard(self, ref):
        for fp in self.board.footprints:
            if fp.ref == ref:
                if fp.courtyard is None:
                    raise JobError("footprint %s has no courtyard" % ref)
                return fp.courtyard
        raise JobError("no footprint %s on the board" % ref)

    def zone(self, key):
        """Zone index for 'courtyard:U1' or a name defined under [zone.NAME]."""
        if key in self._zone_index:
            return self._zone_index[key]
        if key.startswith("courtyard:"):
            g = self._courtyard(key.split(":", 1)[1])
        else:
            spec = self.raw.get("zone", {}).get(key)
            if spec is None:
                raise JobError("unknown zone %r" % key)
            g = self._region(spec)
        self.zones.append(Zone(key, g))
        self._zone_index[key] = len(self.zones)      # 0 = no zone
        return self._zone_index[key]

    # ---------------------------------------------------------------- classes
    def _build_classes(self):
        cl = self.raw.get("class", {})
        if not cl:
            raise JobError("the job defines no [class.*] sections, so there is nothing to route")
        allnets = sorted({p.net for p in self.board.pads if p.net})
        self._class_nets = {}
        for name, c in cl.items():
            pats = [re.compile(p) for p in _aslist(c.get("nets", []))]
            members = [n for n in allnets if any(p.search(n) for p in pats)]
            if not members:
                raise JobError("class %s matches no nets on the board" % name)
            self._class_nets[name] = members
            rep = members[0]
            ncname = c.get("netclass") or R.netclass_of(rep, self.patterns)
            nc = self.project_classes.get(ncname) or self.project_classes.get("Default") or R.NetClass("Default")
            pair = bool(c.get("pair_suffix"))
            dv = lambda typ, court=None, which=("opt", "min"): R.dru_value(self.dru, rep, ncname, typ, court, which)
            # widths: a DRU 'min' is a limit, not the width to route; only 'opt' sets the routing width
            width = c.get("width") or (dv("diff_pair_width", which=("opt",)) if pair else None) \
                or (None if pair else dv("track_width", which=("opt",))) \
                or (nc.diff_pair_width if pair else None) or nc.track_width
            clearance = c.get("clearance") or dv("clearance") or nc.clearance
            via = c.get("via", {})
            vs = via.get("size") or self.default_via.get("size") or nc.via_diameter or dv("via_diameter")
            vd = via.get("drill") or self.default_via.get("drill") or nc.via_drill or dv("hole_size")
            gap = (c.get("gap") or dv("diff_pair_gap", which=("opt", "min")) or nc.diff_pair_gap) if pair else 0.0
            missing = [k for k, v in (("width", width), ("clearance", clearance), ("via size", vs), ("via drill", vd))
                       if not v] + (["gap"] if pair and not gap else [])
            if missing:
                raise JobError("class %s: no value for %s in the job, the .kicad_dru or the .kicad_pro"
                               % (name, ", ".join(missing)))
            lys = c.get("layers", self.layers)
            bad = [l for l in lys if l not in self.layers]
            if bad:
                raise JobError("class %s uses layers %s that are not routing layers" % (name, bad))
            rc = RuleClass(name, float(width), float(clearance), float(vs), float(vd),
                           [self.layers.index(l) for l in lys], float(c.get("via_cost", 1.0)),
                           {self.layers.index(k): float(v) for k, v in c.get("layer_cost", {}).items()},
                           pair, float(gap or 0.0), float(c.get("pair_via_pitch", 0.0)),
                           max_vias=int(c.get("max_vias", 0)), rmax=float(c.get("rmax", self.raw.get("round", {}).get("rmax", 1.0))))
            rc.meander_gap = float(c.get("meander_gap", max(rc.clearance, 3 * rc.width)))
            rc.spacing_same = float(c.get("spacing_same_group", 0.0))
            rc.spacing_other = float(c.get("spacing_other_group", 0.0))
            rc.parent = name
            if pair and not rc.pair_via_pitch:
                rc.pair_via_pitch = max(rc.via_size + rc.clearance, rc.via_drill + self.hole_clearance)
            # zones from the job
            for zkey, zv in c.get("zones", {}).items():
                zi = self.zone(zkey)
                rc.zones[zi] = (float(zv.get("width", rc.width)), float(zv.get("clearance", rc.clearance)))
            # zones from DRU courtyard rules for this class
            for r in self.dru:
                if r.courtyards and r.applies(rep, ncname) and ("track_width" in r.constraints or "clearance" in r.constraints):
                    for ref in r.courtyards:
                        zi = self.zone("courtyard:" + ref)
                        w0, c0 = rc.zones.get(zi, (rc.width, rc.clearance))
                        tw = r.constraints.get("track_width", {})
                        cc = r.constraints.get("clearance", {})
                        if not pair and "min" in tw and not c.get("zones"):
                            w0 = tw["min"]
                        if "min" in cc and not c.get("zones"):
                            c0 = cc["min"]
                        rc.zones[zi] = (w0, c0)
            rc.layer_width = {k: float(v) for k, v in c.get("layer_width", {}).items()}
            self.classes[name] = rc

    # ---------------------------------------------------------------- nets
    def _build_nets(self):
        pads_of = {}
        for p in self.board.pads:
            if p.net:
                pads_of.setdefault(p.net, []).append(p)
        taken = {}
        excl = [re.compile(p) for p in _aslist(self.raw.get("exclude_refs", []))]
        for name, rc in self.classes.items():
            members = self._class_nets[name]
            if rc.pair:
                sp, sn = self.raw["class"][name]["pair_suffix"]
                bases = sorted({n[:-len(sp)] for n in members if n.endswith(sp)})
                for b in bases:
                    P, N = b + sp, b + sn
                    if N not in members:
                        raise JobError("pair %s has no %s net" % (P, N))
                    self._take(taken, P, name); self._take(taken, N, name)
                    pp = [p for p in pads_of[P] if not any(e.search(p.ref) for e in excl)]
                    pn = [p for p in pads_of[N] if not any(e.search(p.ref) for e in excl)]
                    ends = _pair_ends(pp, pn)
                    if ends is None:
                        raise JobError("pair %s/%s: cannot match P and N pads by footprint (%d/%d pads)"
                                       % (P, N, len(pp), len(pn)))
                    self.rnets.append(RNet(len(self.rnets) + 1, b, rc, (P, N), ends))
            else:
                complete = bool(self.raw["class"][name].get("complete", False))
                for n in members:
                    self._take(taken, n, name)
                    ps = [p for p in pads_of[n] if not any(e.search(p.ref) for e in excl)]
                    if len(ps) < 2:
                        continue
                    if complete:
                        # a net that is partly routed: its copper stays, and every pad not yet
                        # reached gets one object from the nearest pad that is
                        comps = self._pad_components(n, ps)
                        if len(comps) < 2:
                            continue
                        main = max(comps, key=len)
                        own = 0
                        for comp in comps:
                            if comp is main:
                                continue
                            q = comp[0]
                            a = min(main, key=lambda m: math.hypot(m.x - q.x, m.y - q.y))
                            r = RNet(len(self.rnets) + 1, "%s+%s" % (n, q.ref), rc, (n,), [a, q])
                            own = own or r.id
                            r.own_id = own
                            self.rnets.append(r)
                        self.keep_nets.add(n)
                        self.complete_nets.add(n)
                        continue
                    self.rnets.append(RNet(len(self.rnets) + 1, n, rc, (n,), ps))
        self.by_name = {r.name: r for r in self.rnets}
        for r in self.rnets:
            for n in r.nets:
                self.by_name.setdefault(n, r)

    def _pad_components(self, net, pads):
        """Pads of ``net`` grouped by what the existing copper already connects."""
        from shapely.geometry import Point
        items = [(set(p.layers), p.geom, p) for p in pads]
        every = {t.layer for t in self.board.tracks} | {ly for p in self.board.pads for ly in p.layers}
        for t in self.board.tracks:
            if t.net == net:
                items.append(({t.layer}, t.geom().buffer(t.width / 2), None))
        for v in self.board.vias:
            if v.net == net:
                items.append((every, Point(v.x, v.y).buffer(v.size / 2), None))
        par = list(range(len(items)))

        def find(i):
            while par[i] != i:
                par[i] = par[par[i]]
                i = par[i]
            return i
        for i in range(len(items)):
            for k in range(i + 1, len(items)):
                if items[i][0] & items[k][0] and items[i][1].intersects(items[k][1]):
                    par[find(i)] = find(k)
        comps = {}
        for i, (_, _, p) in enumerate(items):
            if p is not None:
                comps.setdefault(find(i), []).append(p)
        return list(comps.values())

    def _split_groups(self):
        """Classes with split_groups = true get one subclass per length group (for spacing rules)."""
        import dataclasses
        for name, c in list(self.classes.items()):
            if not self.raw["class"][name].get("split_groups"):
                continue
            for g in self.groups:
                sub = None
                for r in self.rnets:
                    if r.id in g.members and r.cls is c:
                        if sub is None:
                            sub = dataclasses.replace(c, name="%s/%s" % (name, g.name), zones=dict(c.zones),
                                                      layer_cost=dict(c.layer_cost))
                            self.classes[sub.name] = sub
                        r.cls = sub

    def reserved_pads(self):
        """Pads that get a reserved via site: [(pad, via size, via drill)]."""
        if not self.reserve_vias:
            return []
        routed = {n for r in self.rnets for n in r.nets}
        # a little more than the via itself, so that a later job may also keep a margin to this job's copper
        vs = max(c.via_size for c in self.classes.values()) + 2 * float(self.raw.get("reserve_margin", 0.1))
        vd = max(c.via_drill for c in self.classes.values())
        return [(p, vs, vd) for p in self.board.pads
                if p.net and p.net not in routed and self.vias_in_pads.get(p.ref) == "centre"
                and any(x.search(p.net) for x in self.reserve_vias)]

    def margin_of(self, net):
        """Extra keep-away (mm) around existing copper of an unrouted net, from [[fixed]]."""
        for pats, m in self.fixed_margin:
            if any(p_.search(net) for p_ in pats):
                return m
        return 0.0

    def spacing(self, a, b):
        """Extra edge spacing between routed copper of classes a and b (outside neck-down zones)."""
        if a.parent == b.parent:
            if a.name == b.name:
                return a.spacing_same
            return max(a.spacing_other, b.spacing_other)
        for ka in (a.name, a.parent):
            for kb in (b.name, b.parent):
                v = self.spacing_rules.get(frozenset((ka, kb)))
                if v is not None:
                    return v
        return 0.0

    @staticmethod
    def _take(taken, net, cls):
        if net in taken:
            raise JobError("net %s is in classes %s and %s" % (net, taken[net], cls))
        taken[net] = cls

    def _build_groups(self):
        out = []
        for g in self.raw.get("group", []):
            pats = [re.compile(p) for p in _aslist(g["nets"])]
            mem = [r.id for r in self.rnets if any(p.search(r.name) for p in pats)]
            if not mem:
                if self.only:
                    continue
                raise JobError("length group %s matches no routed nets" % g.get("name"))
            ref = -1
            fixed = None
            if g.get("match_to"):
                r = self.by_name.get(g["match_to"])
                if r is None:
                    # a net (or pair base name) that this job does not route: its existing copper is the reference
                    base = g["match_to"]
                    cand = [n for n in {p.net for p in self.board.pads} if n == base or n in (base + "_P", base + "_N")]
                    if not cand:
                        raise JobError("length group %s: match_to %s is not a net on the board" % (g.get("name"), base))
                    fixed = tuple(sorted(cand))
                else:
                    ref = r.id
                    if ref not in mem:
                        mem.append(ref)
            tv = g.get("target_ps", g.get("target"))
            bundle_ = bool(g.get("bundle", False))
            trim = tv == "trim"
            if trim:
                tv = None
            if tv is not None and (ref >= 0 or fixed):
                raise JobError("length group %s: give match_to or a target, not both" % g.get("name"))
            if "tolerance_ps" in g:
                if "target" in g and g["target"] != "trim":
                    raise JobError("length group %s: a ps group takes target_ps" % g.get("name"))
                out.append(Group(g.get("name", "group%d" % len(out)), mem, ref, float(g["tolerance_ps"]),
                                 float(g.get("offset_ps", 0.0)), "ps", fixed, None if tv is None else float(tv), trim, bundle_))
                out[-1].between = tuple(g["between"]) if "between" in g else None
            else:
                if "target_ps" in g and g["target_ps"] != "trim":
                    raise JobError("length group %s: a mm group takes target" % g.get("name"))
                out.append(Group(g.get("name", "group%d" % len(out)), mem, ref, float(g.get("tolerance", 1.0)),
                                 float(g.get("offset", 0.0)), "mm", fixed, None if tv is None else float(tv), trim, bundle_))
                out[-1].between = tuple(g["between"]) if "between" in g else None
        return out


def _aslist(x):
    return [x] if isinstance(x, str) else list(x)


def _pair_ends(pp, pn):
    """Match P and N pads of a pair end by footprint: [(padP, padN), ...]."""
    by = {}
    for p in pp:
        by.setdefault(p.ref, [[], []])[0].append(p)
    for p in pn:
        by.setdefault(p.ref, [[], []])[1].append(p)
    ends = []
    for ref, (a, b) in sorted(by.items()):
        if len(a) != len(b):
            return None
        used = set()
        for x in a:
            y = min((q for q in b if id(q) not in used), key=lambda q: math.hypot(q.x - x.x, q.y - x.y))
            used.add(id(y))
            ends.append((x, y))
    return ends if len(ends) >= 2 else None
