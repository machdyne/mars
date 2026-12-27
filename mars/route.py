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


def group_targets(job, info):
    """Per routing object: (target, lo, hi) window and the group it belongs to."""
    out = {}
    for gr in job.groups:
        lens = {m: info[m]["length"] for m in gr.members if info.get(m, {}).get("ok")}
        if not lens:
            continue
        longest = max(lens.values())
        if gr.ref >= 0 and gr.ref in lens:
            tgt = lens[gr.ref] + gr.offset
            others = [l for m, l in lens.items() if m != gr.ref]
            if others and max(others) > tgt + 0.8 * gr.tolerance:
                # a member is longer than its reference allows: lengthen the reference (and the rest) instead
                tgt = max(others) - 0.5 * gr.tolerance
                out[gr.ref] = (tgt - gr.offset, tgt - gr.offset - 0.25 * gr.tolerance,
                               tgt - gr.offset + 0.25 * gr.tolerance, gr.name)
        else:
            tgt = longest
        for m in lens:
            if m == gr.ref:
                continue
            out[m] = (tgt, tgt - gr.tolerance, tgt + gr.tolerance, gr.name)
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
    frozen = None
    for p in range(job.tune_passes):
        # targets are set once, from the routed lengths, so later passes do not chase a moving reference
        tg = frozen = frozen or group_targets(job, info)
        lines = []
        for m, (tgt, lo, hi, gname) in tg.items():
            L = info[m]["length"]
            if L < lo + 0.3 * (hi - lo) / 2:
                # aim a little above the window floor; the fillets of the new meanders cost some length
                want_lo = (lo + 0.35 * (tgt - lo)) - L
                want_hi = (tgt + 0.5 * (hi - tgt)) - L
                lines.append("%d %.4f %.4f" % (m, max(want_lo, 0.05), max(want_hi, want_lo + 0.05)))
        if not lines:
            break
        with open(os.path.join(wd, "targets.txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
        log("length pass %d: %d objects below their window" % (p + 1, len(lines)))
        run_core("tune", wd, [], log)
        em = Emitter(job, g, log)
        paths = read_paths(os.path.join(wd, "paths.txt"))
        tracks, vias, info = em.emit_all(paths)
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
            tgt, lo, hi, gname = tg[r.id]
            L = info[r.id]["length"]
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
            ls = [info[m]["length"] for m in mem]
            lines.append("group %s: %d members, %.2f .. %.2f mm (tolerance +/-%.2f)" % (gr.name, len(mem), min(ls), max(ls), gr.tolerance))
    for b_ in bad:
        lines.append("  out of window: %s in %s: %.2f mm, window %.2f .. %.2f" % b_)
    if skews:
        lines.append("pair P/N skew: max %.3f mm" % max(s for _, s in skews))
    return dict(unrouted=unrouted, out_of_window=bad, skews=skews, lines=lines, info=info)
