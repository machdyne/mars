"""Design rules from KiCad: net classes from ``.kicad_pro`` and a subset of ``.kicad_dru``.

mars needs, per rule class: track width, clearance, via size/drill and (for
pairs) the pair gap, plus region overrides such as "0.09 mm tracks inside
U1's courtyard". KiCad stores these in two places:

* ``.kicad_pro`` net classes (``track_width``, ``clearance``, ``via_diameter``,
  ``via_drill``, ``diff_pair_width``, ``diff_pair_gap``) and the
  ``netclass_patterns`` that assign nets to them;
* ``.kicad_dru`` custom rules.

Only DRU rules whose conditions mars can evaluate statically are used:
terms ``A.NetClass == 'x'``, ``A.NetName == 'x'``, ``A.intersectsCourtyard('REF')``
/ ``A.insideCourtyard('REF')`` joined with ``&&`` (``B.`` terms are treated
like ``A.``). Every other rule is reported back so the user can see what was
ignored. KiCad's DRC remains the referee.
"""

import fnmatch
import json
import os
import re

from .sexpr import loads, find, get


class NetClass:
    def __init__(self, name, **kw):
        self.name = name
        self.track_width = kw.get("track_width")
        self.clearance = kw.get("clearance")
        self.via_diameter = kw.get("via_diameter")
        self.via_drill = kw.get("via_drill")
        self.diff_pair_width = kw.get("diff_pair_width")
        self.diff_pair_gap = kw.get("diff_pair_gap")

    def __repr__(self):
        return "NetClass(%s)" % self.__dict__


def load_project(path):
    """Return ({class name: NetClass}, [(pattern, class name)]) from a .kicad_pro."""
    if not path or not os.path.exists(path):
        return {}, []
    d = json.load(open(path, encoding="utf-8"))
    ns = d.get("net_settings", {})
    classes = {}
    for c in ns.get("classes", []):
        classes[c["name"]] = NetClass(c["name"], **{k: c.get(k) for k in
                                                    ("track_width", "clearance", "via_diameter", "via_drill",
                                                     "diff_pair_width", "diff_pair_gap")})
    pats = [(p["pattern"], p["netclass"]) for p in ns.get("netclass_patterns", []) or []]
    return classes, pats


def project_rules(path):
    """Board-setup limits from a .kicad_pro (``board.design_settings.rules``)."""
    if not path or not os.path.exists(path):
        return {}
    d = json.load(open(path, encoding="utf-8"))
    return d.get("board", {}).get("design_settings", {}).get("rules", {}) or {}


def netclass_of(net, patterns, assignments=None):
    if assignments and net in assignments:
        return assignments[net]
    for pat, cls in patterns:
        if fnmatch.fnmatchcase(net, pat) or fnmatch.fnmatchcase(net.lstrip("/"), pat):
            return cls
    return "Default"


class DruRule:
    def __init__(self, name, netclasses, netnames, courtyards, constraints, layer, pairs=(), types=None):
        self.types = types or {}         # {"A": "via", "B": "track"}: a rule between item types
        self.pairs = list(pairs)         # inDiffPair() wildcards (base names); empty = any
        self.name = name
        self.netclasses = netclasses     # set; empty = any
        self.netnames = netnames         # set; empty = any
        self.courtyards = courtyards     # list of refs; empty = everywhere
        self.constraints = constraints   # {type: {"min": x, "opt": y, "max": z}}
        self.layer = layer

    def applies(self, net, netclass):
        if self.types:                   # item-type rules are read by dru_typed(), not per net
            return False
        if self.netclasses and netclass not in self.netclasses:
            return False
        if self.netnames and net not in self.netnames:
            return False
        if self.pairs:
            base = re.sub(r"(_P|_N|\+|-|P|N)$", "", net)
            if not any(fnmatch.fnmatchcase(base, p) or fnmatch.fnmatchcase(base + "*", p) for p in self.pairs):
                return False
        return True


_TERM = [
    (re.compile(r"^[AB]\.NetClass\s*==\s*'([^']*)'$"), "class"),
    (re.compile(r"^[AB]\.NetName\s*==\s*'([^']*)'$"), "name"),
    (re.compile(r"^[AB]\.(?:intersectsCourtyard|insideCourtyard|intersectsFrontCourtyard|intersectsBackCourtyard)\('([^']*)'\)$"), "court"),
    (re.compile(r"^([AB])\.Type\s*==\s*'(Track|Via|Arc|Pad)'$", re.I), "type"),
    (re.compile(r"^[AB]\.inDiffPair\('([^']*)'\)$"), "pair"),
]


def load_dru(path):
    """Return (rules usable by mars, [names of rules ignored with the reason])."""
    if not path or not os.path.exists(path):
        return [], []
    text = open(path, encoding="utf-8").read()
    tree = loads("(dru " + text + ")")
    rules, ignored = [], []
    for r in find(tree, "rule"):
        name = str(r[1])
        cond = get(r, "condition")
        classes, names, courts, pairs, ok = set(), set(), [], [], True
        types = {}
        if cond is not None:
            expr = str(cond[1])
            terms = [_unparen(t) for t in expr.split("&&")]
            # one 'a || b' term made only of inDiffPair() tests is allowed
            flat = []
            for t in terms:
                alts = [_unparen(x) for x in t.split("||")]
                if len(alts) > 1 and all(re.match(r"^[AB]\.inDiffPair\('([^']*)'\)$", a) for a in alts):
                    pairs += [re.match(r"^[AB]\.inDiffPair\('([^']*)'\)$", a).group(1) for a in alts]
                else:
                    flat.append(t)
            for term in flat:
                for rx, kind in _TERM:
                    m = rx.match(term)
                    if m:
                        if kind == "class":
                            classes.add(m.group(1))
                        elif kind == "name":
                            names.add(m.group(1))
                        elif kind == "court":
                            courts.append(m.group(1))
                        elif kind == "pair":
                            pairs.append(m.group(1))
                        elif kind == "type":
                            types[m.group(1)] = m.group(2).lower()
                        break
                else:
                    ok = False
                    ignored.append((name, "condition term not understood: %s" % term))
                    break
        if not ok:
            continue
        cons = {}
        for c in find(r, "constraint"):
            typ = str(c[1])
            vals = {}
            for sub in c[2:]:
                if isinstance(sub, list) and len(sub) >= 2 and str(sub[0]) in ("min", "opt", "max"):
                    vals[str(sub[0])] = _mm(sub[1])
            cons[typ] = vals
        layer = get(r, "layer")
        if types and (classes or names or courts or pairs or layer):
            ignored.append((name, "item-type rule with other conditions: not used"))
            continue
        rules.append(DruRule(name, classes, names, courts, cons, str(layer[1]) if layer else None, pairs, types))
    return rules, ignored


def _unparen(t):
    t = t.strip()
    while t.startswith("(") and t.endswith(")"):
        depth = 0
        for i, ch in enumerate(t):
            depth += ch == "("
            depth -= ch == ")"
            if depth == 0 and i < len(t) - 1:
                return t
        t = t[1:-1].strip()
    return t


def _mm(v):
    if isinstance(v, (int, float)):
        return float(v)
    s = str(v).strip()
    m = re.match(r"^([0-9.]+)\s*(mm|mil|um)?$", s)
    if not m:
        raise ValueError("cannot read DRU value %r" % v)
    x = float(m.group(1))
    return {"mm": x, None: x, "mil": x * 0.0254, "um": x / 1000}[m.group(2)]


def dru_value(rules, net, netclass, typ, court=None, which=("opt", "min")):
    """Last matching rule wins (KiCad semantics). ``court``: courtyard ref the
    location is inside, or None for 'outside every courtyard rule'."""
    best = None
    for r in rules:
        if typ not in r.constraints or not r.applies(net, netclass):
            continue
        if r.courtyards and court not in r.courtyards:
            continue
        if not r.courtyards and court is not None:
            pass   # a global rule still applies inside a courtyard unless overridden later
        v = r.constraints[typ]
        for w in which:
            if w in v:
                best = v[w]
                break
    return best


def dru_typed(rules, typ, a, b, which=("min",)):
    """A rule between two item types, e.g. dru_typed(rules, "clearance", "via", "track"):
    the last matching rule wins. Arc counts as track. Returns None if no rule applies."""
    norm = lambda t: "track" if t == "arc" else t
    best = None
    for r in rules:
        if not r.types or typ not in r.constraints:
            continue
        ta, tb = norm(r.types.get("A", "")), norm(r.types.get("B", ""))
        if sorted((ta, tb)) != sorted((a, b)):
            continue
        v = r.constraints[typ]
        for w in which:
            if w in v:
                best = v[w]
                break
    return best
