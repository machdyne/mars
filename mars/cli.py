"""Command line: ``mars route JOB``, ``mars check JOB [BOARD]``, ``mars info JOB``."""

import argparse
import sys

from . import __version__


def main(argv=None):
    ap = argparse.ArgumentParser(prog="mars", description="Auto-router for KiCad boards: length-matched buses and coupled pairs, finished with arcs.")
    ap.add_argument("--version", action="version", version="mars " + __version__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("route", help="route the nets of a job and write the output board")
    r.add_argument("job")
    r.add_argument("-o", "--output", help="output board (default: the job's 'output')")
    r.add_argument("--board", help="input board (default: the job's 'board')")
    r.add_argument("--work", help="keep intermediate files in this directory")
    r.add_argument("--no-check", action="store_true", help="skip the checks after routing")
    r.add_argument("--seed", type=int, help="random seed (default: the job's 'seed')")
    r.add_argument("--from-checkpoint", action="store_true", help="with --work DIR of a run that was stopped: go on from DIR/checkpoint.txt instead of routing again")
    r.add_argument("--seeds", type=int, default=1, help="route with this many seeds (from the seed on) and keep the best board; stops at the first that passes the checks")
    r.add_argument("--parallel", type=int, default=1, help="with --seeds: how many to run at a time")
    c = sub.add_parser("check", help="check a routed board against the job's rules")
    c.add_argument("job")
    c.add_argument("board", nargs="?", help="board to check (default: the job's output)")
    c.add_argument("--report", help="write the report to this file")
    st = sub.add_parser("stitch", help="add return-path vias and decoupling caps next to layer changes")
    st.add_argument("job")
    st.add_argument("board", nargs="?", help="board (default: the job's output); zones must be filled")
    st.add_argument("-o", "--output", required=True)
    st.add_argument("--no-caps", action="store_true", help="only place stitching vias")
    st.add_argument("--fills", help="a copy of the board with zones filled, if BOARD has no fills")
    tn = sub.add_parser("tune", help="match lengths/delays on an already routed board (adds meanders)")
    tn.add_argument("job")
    tn.add_argument("board")
    tn.add_argument("-o", "--output", required=True)
    tn.add_argument("--max-ref-shift", type=float, default=60.0, help="most a group reference may be lengthened (ps or mm)")
    fi = sub.add_parser("finish", help="bring a routed board into its length windows (tune, reroute long/short members)")
    fi.add_argument("job")
    fi.add_argument("board")
    fi.add_argument("-o", "--output", required=True)
    fi.add_argument("--rounds", type=int, default=4)
    ds = sub.add_parser("deskew", help="even out P and N of routed pairs with small bumps on the shorter track")
    ds.add_argument("job")
    ds.add_argument("board")
    ds.add_argument("-o", "--output", required=True)
    ds.add_argument("--limit", type=float, default=0.1, help="skew left alone (mm)")
    x = sub.add_parser("si", help="field-solver table: impedance, delay and crosstalk per layer")
    x.add_argument("job")
    x.add_argument("--width", type=float, help="track width (default: each class's width)")
    i = sub.add_parser("info", help="show the rules and routing objects a job resolves to")
    i.add_argument("job")
    a = ap.parse_args(argv)

    from .job import Job, JobError
    try:
        if a.cmd == "route":
            from .route import route
            from .check import check
            job = Job(a.job, board_override=a.board)
            if a.output:
                import os
                job.output = os.path.abspath(a.output)
            if a.seed is not None:
                job.seed = a.seed
            if a.seeds > 1:
                from .seeds import route_seeds
                return route_seeds(a, job)
            s = route(job, workdir=a.work, checkpoint=a.from_checkpoint)
            if not a.no_check:
                rep = check(Job(a.job, board_override=a.board), job.output)
                print(rep.text())
                return 0 if rep.ok and not s["unrouted"] else 1
            return 0 if not s["unrouted"] else 1
        if a.cmd == "check":
            from .check import check
            try:
                job = Job(a.job)
            except FileNotFoundError:
                if not a.board:
                    raise
                job = Job(a.job, board_override=a.board)      # the job's own board is not there (yet)
            rep = check(job, a.board or job.output)
            txt = rep.text()
            print(txt)
            if a.report:
                open(a.report, "w").write(txt + "\n")
            return 0 if rep.ok else 1
        if a.cmd == "stitch":
            from .stitch import stitch
            job = Job(a.job)
            r = stitch(job, a.board or job.output, a.output, caps=not a.no_caps, fills=a.fills)
            for net, x, y, lc, need, kind in r["left"]:
                print("  not served: %s at (%.2f, %.2f) %s needs %s" % (net, x, y, lc, need))
            return 0 if not r["left"] else 1
        if a.cmd == "finish":
            from .finish import finish
            sc = finish(a.job, a.board, a.output, rounds=a.rounds)
            return 0 if sc[0] == 0 and sc[1] == 0 else 1
        if a.cmd == "deskew":
            from .boardtune import deskew_board
            job = Job(a.job, board_override=a.board)
            deskew_board(job, a.board, a.output, limit=a.limit, log=print)
            return 0
        if a.cmd == "tune":
            from .boardtune import tune_board
            job = Job(a.job)
            rep = tune_board(job, a.board, a.output, max_ref_shift=a.max_ref_shift)
            for name, shift, short in rep:
                print("group %s: reference +%.1f, %d members still short" % (name, shift, short))
            return 0 if all(s == 0 for _, _, s in rep) else 1
        if a.cmd == "si":
            from .si import SI
            job = Job(a.job)
            si = SI(job, job.board)
            print("reference planes: %s" % ", ".join(sorted(si.stack.planes)))
            widths = sorted({a.width} if a.width else {c.width for c in job.classes.values() if not c.pair})
            for ly in job.layers:
                for w in widths:
                    z0, td, ee = si.lines.single(ly, w)
                    print("%-7s w %.3f: Z0 %5.1f ohm, %.2f ps/mm, er_eff %.2f, ref %s at %.3f mm"
                          % (ly, w, z0, td, ee, si.stack.ref_plane(ly), si.stack.height(ly) or 0))
                    gaps, kb, kf = si.coupling_table(ly, w, [0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5])
                    print("         gap   " + " ".join("%6.2f" % g for g in gaps))
                    print("         NEXT% " + " ".join("%6.2f" % (100 * k) for k in kb))
                    print("         FEXT%%/10mm@%.0fps " % si.tr + " ".join("%5.2f" % (100 * k * 10 / si.tr) for k in kf))
            for c in job.classes.values():
                if c.pair:
                    for li in c.layers:
                        ly = job.layers[li]
                        print("pair %s on %s: Zdiff %.1f ohm" % (c.name, ly, si.lines.pair(ly, c.width, c.gap)["z_diff"]))
            return 0
        if a.cmd == "info":
            job = Job(a.job)
            print("board %s, routing layers %s, grid %.3f mm" % (job.board_path, ", ".join(job.layers), job.grid))
            print("holes: hole to hole %.3f, copper to hole %.3f; via to track %s; board edge %.3f" % (
                job.hole_clearance, job.hole_copper,
                ("%.3f" % job.via_track_clearance) if job.via_track_clearance else "class clearance", job.edge_clearance))
            for c in job.classes.values():
                print("class %s: width %.3f, clearance %.3f, via %.3f/%.3f, layers %s%s" % (
                    c.name, c.width, c.clearance, c.via_size, c.via_drill, [job.layers[l] for l in c.layers],
                    ", pair gap %.3f, pair via pitch %.3f" % (c.gap, c.pair_via_pitch) if c.pair else ""))
                for zi, (w, k) in c.zones.items():
                    print("  in %s: width %.3f, clearance %.3f" % (job.zones[zi - 1].name, w, k))
            print("%d routing objects (%d pairs)" % (len(job.rnets), sum(r.is_pair for r in job.rnets)))
            for g in job.groups:
                print("group %s: %d members, tolerance %.2f, reference %s" % (
                    g.name, len(g.members), g.tolerance, next((r.name for r in job.rnets if r.id == g.ref), "longest")))
            for name, why in job.dru_ignored:
                print("DRU rule %r not used: %s" % (name, why))
            return 0
    except JobError as e:
        print("mars: %s" % e, file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
