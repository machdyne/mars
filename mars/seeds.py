"""Route a job with several seeds and keep the best board.

The negotiation is deterministic for a seed, but small changes early on lead to different
boards, and on a tight board not every one of them meets every window. Each seed is a full
run in its own process; the boards are scored with the job's own checks.
"""
import os
import shutil
import subprocess
import sys
import tempfile
import time

from .check import check
from .job import Job

HARD = ("unconnected", "clearance", "width", "corner", "skew")


def score(job_path, board_override, out):
    """Lower is better: (hard faults, lengths outside, other findings, sum of worst offsets in tolerances)."""
    if not os.path.exists(out):
        return (10 ** 6, 0, 0, 0.0), None
    job = Job(job_path, board_override=board_override)
    rep = check(job, out)
    hard = sum(len(rep.items.get(k, [])) for k in HARD)
    other = sum(len(v) for k, v in rep.items.items() if k not in HARD and k != "length")
    off = 0.0
    for gr in job.groups:
        st = rep.stats.get("group " + gr.name, "")
        if "worst offset" in st:
            off += float(st.split("worst offset")[1].split()[0]) / max(gr.tolerance, 1e-9)
    return (hard, len(rep.items.get("length", [])), other, round(off, 4)), rep


def route_seeds(a, job):
    seeds = [job.seed + k for k in range(a.seeds)]
    tmp = a.work or tempfile.mkdtemp(prefix="mars_seeds_")
    os.makedirs(tmp, exist_ok=True)
    best = None
    running = []

    def start(seed):
        out = os.path.join(tmp, "seed%d.kicad_pcb" % seed)
        cmd = [sys.executable, "-m", "mars", "route", a.job, "-o", out, "--seed", str(seed), "--no-check",
               "--work", os.path.join(tmp, "w%d" % seed)]
        if a.board:
            cmd += ["--board", a.board]
        log = open(os.path.join(tmp, "seed%d.log" % seed), "w")
        env = dict(os.environ)
        env["PYTHONPATH"] = os.pathsep.join([os.path.dirname(os.path.dirname(os.path.abspath(__file__)))] +
                                            ([env["PYTHONPATH"]] if env.get("PYTHONPATH") else []))
        return seed, out, subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env), log

    todo = list(seeds)
    done_ok = False
    while (todo and not done_ok) or running:
        while todo and not done_ok and len(running) < max(1, a.parallel):
            running.append(start(todo.pop(0)))
        while all(r[2].poll() is None for r in running):      # whichever finishes first
            time.sleep(1.0)
        seed, out, proc, log = running.pop(next(i for i, r in enumerate(running) if r[2].poll() is not None))
        log.close()
        sc, rep = score(a.job, a.board, out)
        print("seed %d: %d hard faults, %d lengths outside, %d other findings, offsets %.2f" % ((seed,) + sc))
        if best is None or sc < best[0]:
            best = (sc, seed, out, rep)
        if sc[0] == 0 and sc[1] == 0:
            done_ok = True                    # good enough: let the ones already running finish, start no more
    sc, seed, out, rep = best
    if rep is None:
        print("no seed produced a board")
        return 1
    shutil.copyfile(out, job.output)
    print("kept seed %d -> %s" % (seed, job.output))
    print(rep.text())
    if not a.work:
        shutil.rmtree(tmp, ignore_errors=True)
    return 0 if sc[0] == 0 and sc[1] == 0 else 1
