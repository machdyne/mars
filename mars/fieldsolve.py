"""2D quasi-static field solver for PCB transmission lines.

Solves Laplace's equation on the cross-section of a stackup (finite volumes on
a graded rectilinear grid, scipy sparse solve) for N rectangular conductors on
one copper layer, between the nearest reference planes above and below. From
the Maxwell capacitance matrix with the real dielectrics (C) and in vacuum
(C0) it derives

* L = C0^-1 / c^2 (per metre),
* single-line impedance and delay (ps/mm), effective permittivity,
* odd/even/differential impedance of a pair,
* backward (NEXT) and forward (FEXT) crosstalk coefficients between two lines.

Lossless, quasi-TEM. Good to a few percent against published microstrip /
stripline values for normal PCB geometries; use it for design rules, not for
sign-off.
"""

import functools
import math
from dataclasses import dataclass

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

C0 = 299792458.0
EPS0 = 8.8541878128e-12


@dataclass
class Layer:
    name: str
    kind: str          # "copper", "dielectric", "mask"
    t: float           # thickness, mm
    er: float = 1.0


class Stackup:
    """Physical stack from top (F.Mask/F.Cu) to bottom (B.Cu/B.Mask)."""

    def __init__(self, layers, planes=()):
        self.layers = layers
        self.planes = set(planes)        # copper layer names that act as reference planes
        z = 0.0
        self.z = {}                      # copper name -> (z_top, z_bottom), z grows downwards
        self.span = []
        for ly in layers:
            self.span.append((ly, z, z + ly.t))
            if ly.kind == "copper":
                self.z[ly.name] = (z, z + ly.t)
            z += ly.t
        self.total = z

    @classmethod
    def from_board(cls, board_tree, planes=(), default=None):
        from .sexpr import get, find, val
        st = get(get(board_tree, "setup") or [], "stackup")
        if st is None:
            if default is None:
                raise ValueError("the board has no stackup; give one in the job ([stackup])")
            return default
        layers = []
        for ly in find(st, "layer"):
            name = str(ly[1])
            typ = str(val(ly, "type", default=""))
            t = val(ly, "thickness")
            if typ == "copper":
                layers.append(Layer(name, "copper", float(t or 0.035)))
            elif typ in ("core", "prepreg"):
                # KiCad can hold several sublayers in one dielectric; use the first thickness/er
                layers.append(Layer(name, "dielectric", float(t or 0.1), float(val(ly, "epsilon_r", default=4.5))))
            elif "Solder Mask" in typ and t:
                layers.append(Layer(name, "mask", float(t), float(val(ly, "epsilon_r", default=3.5))))
        return cls(layers, planes)

    def neighbours(self, layer):
        """Nearest plane above and below a copper layer (names or None)."""
        cu = [l.name for l in self.layers if l.kind == "copper"]
        i = cu.index(layer)
        up = next((c for c in reversed(cu[:i]) if c in self.planes), None)
        dn = next((c for c in cu[i + 1:] if c in self.planes), None)
        return up, dn

    def ref_plane(self, layer):
        """The reference plane closest to a signal layer (the one carrying most of the return current)."""
        up, dn = self.neighbours(layer)
        zt, zb = self.z[layer]
        d_up = zt - self.z[up][1] if up else math.inf
        d_dn = self.z[dn][0] - zb if dn else math.inf
        if d_up == d_dn == math.inf:
            return None
        return up if d_up <= d_dn else dn

    def height(self, layer):
        p = self.ref_plane(layer)
        if p is None:
            return None
        zt, zb = self.z[layer]
        return (zt - self.z[p][1]) if self.z[p][1] <= zt else (self.z[p][0] - zb)


def _graded(points, hmin, hmax, ratio=1.25):
    """Grid lines through all breakpoints, refined to hmin near them, growing to hmax."""
    pts = sorted(set(round(p, 9) for p in points))
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        L = b - a
        if L <= hmin * 1.5:
            out.append(b)
            continue
        # grow from both ends towards the middle
        left, right = [a], [b]
        h = hmin
        while True:
            if left[-1] + h >= right[-1] - h:
                break
            left.append(left[-1] + h)
            if left[-1] + h >= right[-1] - h:
                break
            right.append(right[-1] - h)
            h = min(h * ratio, hmax)
        out += left[1:] + right[::-1]
    return np.array(sorted(set(round(p, 9) for p in out)))


def solve(stack, layer, widths, xs, hmin=None, air_above=None, with_vacuum=True):
    """Capacitance matrices (F/m) for conductors on ``layer``.

    widths, xs: per conductor width and centre x (mm). Returns (C, C0).
    """
    up, dn = stack.neighbours(layer)
    zt, zb = stack.z[layer]
    tcu = zb - zt
    # vertical extent: from the plane above (or air above the top surface) to the plane below (or air)
    z_lo = stack.z[up][1] if up else None
    z_hi = stack.z[dn][0] if dn else None
    h_ref = max(min((zt - z_lo) if z_lo is not None else 1e9, (z_hi - zb) if z_hi is not None else 1e9), 0.02)
    if z_lo is None:
        z_lo = -(air_above or max(10 * h_ref, 1.0))            # air above the top of the board (z < 0)
    if z_hi is None:
        z_hi = stack.total + (air_above or max(10 * h_ref, 1.0))
    span = max(xs) - min(xs) + max(widths)
    xw = span / 2 + max(15 * h_ref, 2.0)
    xc = (max(xs) + min(xs)) / 2
    if hmin is None:
        hmin = min(min(widths) / 12, tcu / 3, h_ref / 12)
    xb = [xc - xw, xc + xw] + [x - w / 2 for x, w in zip(xs, widths)] + [x + w / 2 for x, w in zip(xs, widths)]
    zbp = [z_lo, z_hi, zt, zb]
    for (ly, a, b) in stack.span:
        for q in (a, b):
            if z_lo <= q <= z_hi:
                zbp.append(q)
    X = _graded(xb, hmin, max(h_ref, hmin * 4))
    Z = _graded(zbp, hmin, max(h_ref, hmin * 4))
    nx, nz = len(X), len(Z)
    # permittivity per cell (between grid lines)
    xm = (X[:-1] + X[1:]) / 2
    zm = (Z[:-1] + Z[1:]) / 2
    er = np.ones((nz - 1, nx - 1))
    for (ly, a, b) in stack.span:
        m = (zm > a) & (zm < b)
        if not m.any():
            continue
        if ly.kind in ("dielectric", "mask"):
            er[m, :] = ly.er
        elif ly.kind == "copper":
            # copper layers are embedded in resin: take the dielectric next to it (prefer prepreg below/above)
            idx = stack.layers.index(ly)
            nb = [l for l in (stack.layers[idx - 1] if idx > 0 else None,
                              stack.layers[idx + 1] if idx + 1 < len(stack.layers) else None)
                  if l is not None and l.kind in ("dielectric", "mask")]
            er[m, :] = max(l.er for l in nb) if nb else 1.0
    # a top/bottom copper layer is not embedded: above it there is mask (if any) then air.
    # Mask is modelled as a slab of its thickness over the copper level plus the copper itself.
    cu_names = [l.name for l in stack.layers if l.kind == "copper"]
    for outer, side in ((cu_names[0], -1), (cu_names[-1], 1)):
        if outer != layer:
            continue
        a, b = stack.z[outer]
        mask = next((l for l in stack.layers if l.kind == "mask" and
                     (stack.layers.index(l) < stack.layers.index(next(x for x in stack.layers if x.name == outer))) == (side < 0)), None)
        mt = mask.t if mask else 0.0
        mer = mask.er if mask else 1.0
        if side < 0:
            mreg = (zm > a - mt) & (zm < b)
        else:
            mreg = (zm > a) & (zm < b + mt)
        er[mreg, :] = mer
        if side < 0:
            er[zm < a - mt, :] = 1.0
        else:
            er[zm > b + mt, :] = 1.0
    # Dirichlet nodes: planes (top/bottom boundary rows if they are planes), conductors
    fixed = np.full((nz, nx), -1, np.int32)      # -1 free, 0 ground, k>0 conductor k
    if up:
        fixed[0, :] = 0
    if dn:
        fixed[-1, :] = 0
    for k, (x, w) in enumerate(zip(xs, widths), start=1):
        mx = (X >= x - w / 2 - 1e-9) & (X <= x + w / 2 + 1e-9)
        mz = (Z >= zt - 1e-9) & (Z <= zb + 1e-9)
        fixed[np.ix_(mz, mx)] = k
    # far boundaries: open (Neumann) left/right; air boundary top/bottom (if no plane): ground far away
    if not up:
        fixed[0, :] = 0
    if not dn:
        fixed[-1, :] = 0
    res = []
    for eps in ([er, np.ones_like(er)] if with_vacuum else [er]):
        res.append(_capacitance(X, Z, eps, fixed, len(xs)))
    return tuple(res) if with_vacuum else res[0]


def _capacitance(X, Z, er, fixed, ncond):
    nx, nz = len(X), len(Z)
    dx = np.diff(X) * 1e-3
    dz = np.diff(Z) * 1e-3
    N = nx * nz
    idx = lambda j, i: j * nx + i
    rows, cols, vals = [], [], []

    def cell_er(j, i):
        if 0 <= j < nz - 1 and 0 <= i < nx - 1:
            return er[j, i]
        return 0.0

    # conductance between node (j,i) and its neighbours, finite volume (control volume around node)
    # horizontal link (j,i)-(j,i+1): face spans half cells above and below
    def add(a, b, g):
        rows.extend([a, a, b, b])
        cols.extend([a, b, b, a])
        vals.extend([g, -g, g, -g])

    for j in range(nz):
        zl = dz[j - 1] / 2 if j > 0 else 0.0
        zh = dz[j] / 2 if j < nz - 1 else 0.0
        for i in range(nx - 1):
            g = (cell_er(j - 1, i) * zl + cell_er(j, i) * zh) / dx[i]
            if g > 0:
                add(idx(j, i), idx(j, i + 1), g)
    for i in range(nx):
        xl = dx[i - 1] / 2 if i > 0 else 0.0
        xh = dx[i] / 2 if i < nx - 1 else 0.0
        for j in range(nz - 1):
            g = (cell_er(j, i - 1) * xl + cell_er(j, i) * xh) / dz[j]
            if g > 0:
                add(idx(j, i), idx(j + 1, i), g)
    K = sp.csr_matrix((np.array(vals) * EPS0, (rows, cols)), shape=(N, N))
    f = fixed.ravel()
    free = np.nonzero(f < 0)[0]
    fix = np.nonzero(f >= 0)[0]
    Kff = K[free][:, free].tocsc()
    Kfx = K[free][:, fix]
    lu = spla.splu(Kff)
    C = np.zeros((ncond, ncond))
    for k in range(1, ncond + 1):
        vfix = (f[fix] == k).astype(float)
        phi = np.zeros(N)
        phi[fix] = vfix
        phi[free] = lu.solve(-(Kfx @ vfix))
        q = K @ phi                                   # net charge (flux out) at every node
        for m in range(1, ncond + 1):
            C[m - 1, k - 1] = q[f == m].sum()
    return C


def _lc(C, Cv):
    L = np.linalg.inv(Cv) / C0 ** 2
    return L, C


@functools.lru_cache(maxsize=4096)
def _single(stack_key, layer, w):
    stack = _STACKS[stack_key]
    C, Cv = solve(stack, layer, [w], [0.0])
    L, C = _lc(C, Cv)
    z0 = math.sqrt(L[0, 0] / C[0, 0])
    td = math.sqrt(L[0, 0] * C[0, 0]) * 1e12 / 1e3       # ps per mm
    return z0, td, C[0, 0] / Cv[0, 0]


@functools.lru_cache(maxsize=4096)
def _pair(stack_key, layer, w, gap):
    stack = _STACKS[stack_key]
    p = w + gap
    C, Cv = solve(stack, layer, [w, w], [-p / 2, p / 2])
    L, C = _lc(C, Cv)
    Ls, Lm = L[0, 0], L[0, 1]
    Cs, Cm = C[0, 0], -C[0, 1]          # Maxwell matrix: off-diagonal is negative
    Ctot = Cs                            # self + mutual (Maxwell diagonal)
    zodd = math.sqrt((Ls - Lm) / (Cs + Cm))
    zeven = math.sqrt((Ls + Lm) / (Cs - Cm))
    kb = 0.25 * (Lm / Ls + Cm / Ctot)
    # FEXT: V_far / V_agg = kf * length / t_rise, kf in s/m
    v = 1 / math.sqrt(Ls * Cs)
    kf = 0.5 * (Cm / Ctot - Lm / Ls) / v
    return dict(z_odd=zodd, z_even=zeven, z_diff=2 * zodd, z_common=zeven / 2, kb=kb,
                kf_ps_per_mm=kf * 1e12 / 1e3, td_odd=math.sqrt((Ls - Lm) * (Cs + Cm)) * 1e9,
                td_even=math.sqrt((Ls + Lm) * (Cs - Cm)) * 1e9)


_STACKS = {}


def register(stack):
    key = id(stack)
    _STACKS[key] = stack
    return key


class Lines:
    """Cached per-stackup queries."""

    def __init__(self, stack):
        self.stack = stack
        self.key = register(stack)

    def single(self, layer, w):
        """(Z0 ohm, delay ps/mm, effective er)"""
        return _single(self.key, layer, round(w, 5))

    def pair(self, layer, w, gap):
        return _pair(self.key, layer, round(w, 5), round(gap, 5))

    def delay(self, layer, w):
        return self.single(layer, w)[1]

    def via_delay(self, la, lb):
        """Rough via barrel delay between two copper layers (ps): its length at the board's mean permittivity."""
        za = sum(self.stack.z[la]) / 2
        zb = sum(self.stack.z[lb]) / 2
        diel = [l for l in self.stack.layers if l.kind == "dielectric"]
        er = sum(l.er * l.t for l in diel) / max(sum(l.t for l in diel), 1e-9)
        return abs(za - zb) * math.sqrt(er) / (C0 * 1e-9)    # mm / (mm/ps)


def _stub():
    pass
