"""The routing pipeline: prepare, route, emit with fillets, tune lengths, write the board."""

import os
import shutil
import subprocess
import tempfile
import time

from . import prep
from .emit import Emitter, read_paths

HERE = os.path.dirname(os.path.abspath(__file__))


def core_binary():
    """Path of the marscore binary; build it from core/marscore.c if needed."""
    env = os.environ.get("MARSCORE")
    if env:
        return env
    for cand in (os.path.join(HERE, "_bin", "marscore"), os.path.join(HERE, "..", "core", "marscore")):
        if os.path.exists(cand):
            return os.path.abspath(cand)
    w = shutil.which("marscore")
    if w:
        return w
    src = os.path.join(HERE, "..", "core", "marscore.c")
    if not os.path.exists(src):
        src = os.path.join(HERE, "core", "marscore.c")
    out = os.path.join(HERE, "_bin", "marscore")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    subprocess.run(["cc", "-O3", "-o", out, src, "-lm"], check=True)
    return out


def run_core(cmd, wd, extra=(), log=print):
    t = time.time()
    p = subprocess.run([core_binary(), cmd, wd] + list(extra), capture_output=True, text=True)
    for line in p.stderr.splitlines():
        log("  " + line)
    if p.returncode != 0:
        raise RuntimeError("marscore %s failed (exit %d)" % (cmd, p.returncode))
    log("  marscore %s: %.1f s" % (cmd, time.time() - t))


def add_delays(job, info, tracks, vias, si=None):
    """Put each routed object's delay (ps) into info, if the job has delay-based groups or [si]."""
    if not any(g.unit == "ps" for g in job.groups) and "si" not in job.raw:
        return None
    from .si import SI
    si = si or SI(job, job.board)
    T, V = {}, {}
    for t in tracks:
        T.setdefault(t.net, []).append(t)
    for v in vias:
        V.setdefault(v.net, []).append(v)
    for r in job.rnets:
        if not info.get(r.id, {}).get("ok"):
            continue
        ds = {}
        for k, n in enumerate(r.nets):
            pads = [e[k] for e in r.pads] if r.is_pair else r.pads
            ds[n] = si.net_delay(n, T.get(n, []), V.get(n, []), pads)
        info[r.id]["delays"] = ds
        info[r.id]["delay"] = sum(ds.values()) / len(ds)
    return si


_FIXED = {}


def fixed_metric(job, gr):
    """Length or delay of a group's fixed (not routed) reference, from the input board's copper."""
    key = (id(job), gr.name)
    if key not in _FIXED:
        b = job.board
        vals = []
        si = None
        if gr.unit == "ps":
            from .si import SI
            si = SI(job, b)
        for n in gr.fixed_ref:
            ts = [t for t in b.tracks if t.net == n]
            if gr.unit == "ps":
                vs = [v for v in b.vias if v.net == n]
                pads = [p for p in b.pads if p.net == n]
                vals.append(si.net_delay(n, ts, vs, pads))
            else:
                vals.append(sum(t.length() for t in ts))
        _FIXED[key] = sum(vals) / len(vals)
    return _FIXED[key]


def metric(gr):
    return "delay" if gr.unit == "ps" else "length"


def group_targets(job, info):
    """Per routing object: (target, lo, hi, group name, unit) window."""
    out = {}
    for gr in job.groups:
        lens = {m: info[m][metric(gr)] for m in gr.members if info.get(m, {}).get("ok")}
        if not lens:
            continue
        longest = max(lens.values())
        if gr.fixed_ref:
            tgt = fixed_metric(job, gr) + gr.offset
            for m in lens:
                out[m] = (tgt, tgt - gr.tolerance, tgt + gr.tolerance, gr.name, gr.unit)
            continue
        if gr.ref >= 0 and gr.ref in lens:
            tgt = lens[gr.ref] + gr.offset
            others = [l for m, l in lens.items() if m != gr.ref]
            if others and max(others) > tgt + 0.8 * gr.tolerance:
                # a member is longer than its reference allows: lengthen the reference (and the rest) instead
                tgt = max(others) - 0.5 * gr.tolerance
                out[gr.ref] = (tgt - gr.offset, tgt - gr.offset - 0.25 * gr.tolerance,
                               tgt - gr.offset + 0.25 * gr.tolerance, gr.name, gr.unit)
        else:
            tgt = longest
        for m in lens:
            if m == gr.ref:
                continue
            out[m] = (tgt, tgt - gr.tolerance, tgt + gr.tolerance, gr.name, gr.unit)
    return out


def route(job, workdir=None, log=print, keep=False):
    wd = workdir or tempfile.mkdtemp(prefix="mars-")
    os.makedirs(wd, exist_ok=True)
    log("mars: %s -> %s" % (os.path.basename(job.board_path), os.path.basename(job.output)))
    for name, why in job.dru_ignored:
        log("  note: DRU rule %r not used (%s)" % (name, why))
    g = prep.build(job, wd, log)
    run_core("route", wd, ["-i", str(job.iterations), "-s", str(job.seed)], log)
    em = Emitter(job, g, log)
    paths = read_paths(os.path.join(wd, "paths.txt"))
    tracks, vias, info = em.emit_all(paths)
    si = add_delays(job, info, tracks, vias)
    frozen = None
    for p in range(job.tune_passes):
        # targets are set once, from the routed lengths, so later passes do not chase a moving reference
        tg = frozen = frozen or group_targets(job, info)
        lines = []
        for m, (tgt, lo, hi, gname, unit) in tg.items():
            L = info[m]["delay" if unit == "ps" else "length"]
            if L < lo + 0.3 * (hi - lo) / 2:
                # aim a little above the window floor; the fillets of the new meanders cost some length
                want_lo = (lo + 0.35 * (tgt - lo)) - L
                want_hi = (tgt + 0.5 * (hi - tgt)) - L
                eps = 0.3 if unit == "ps" else 0.05
                lines.append("%d %.4f %.4f %d" % (m, max(want_lo, eps), max(want_hi, want_lo + eps), int(unit == "ps")))
        if not lines:
            break
        with open(os.path.join(wd, "targets.txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
        log("length pass %d: %d objects below their window" % (p + 1, len(lines)))
        run_core("tune", wd, [], log)
        em = Emitter(job, g, log)
        paths = read_paths(os.path.join(wd, "paths.txt"))
        tracks, vias, info = em.emit_all(paths)
        add_delays(job, info, tracks, vias, si)
    b = job.board
    routed_nets = [n for r in job.rnets for n in r.nets]
    if job.clear_existing:
        b.remove_tracks(routed_nets)
    for t in tracks:
        b.add_track(t)
    for v in vias:
        b.add_via(v)
    b.save(job.output)
    summary = summarize(job, info)
    for line in summary["lines"]:
        log(line)
    if not keep and workdir is None:
        shutil.rmtree(wd, ignore_errors=True)
    return summary


def summarize(job, info):
    lines = []
    unrouted = [r.name for r in job.rnets if not info.get(r.id, {}).get("ok")]
    tg = group_targets(job, info)
    bad = []
    for r in job.rnets:
        if r.id in tg and info[r.id].get("ok"):
            tgt, lo, hi, gname, unit = tg[r.id]
            L = info[r.id]["delay" if unit == "ps" else "length"]
            if not (lo - 1e-6 <= L <= hi + 1e-6):
                bad.append((r.name, gname, L, lo, hi))
    skews = []
    for r in job.rnets:
        if r.is_pair and info.get(r.id, {}).get("ok"):
            l = info[r.id]["lengths"]
            skews.append((r.name, abs(l[r.nets[0]] - l[r.nets[1]])))
    lines.append("routed %d of %d objects" % (len(job.rnets) - len(unrouted), len(job.rnets)))
    if unrouted:
        lines.append("unrouted: " + ", ".join(unrouted))
    for gr in job.groups:
        mem = [m for m in gr.members if info.get(m, {}).get("ok")]
        if mem:
            ls = [info[m][metric(gr)] for m in mem]
            lines.append("group %s: %d members, %.2f .. %.2f %s (tolerance +/-%.2f)" % (gr.name, len(mem), min(ls), max(ls), gr.unit, gr.tolerance))
    for b_ in bad:
        lines.append("  out of window: %s in %s: %.2f, window %.2f .. %.2f" % b_)
    if skews:
        lines.append("pair P/N skew: max %.3f mm" % max(s for _, s in skews))
    return dict(unrouted=unrouted, out_of_window=bad, skews=skews, lines=lines, info=info)
