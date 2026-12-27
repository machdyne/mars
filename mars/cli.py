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
    c = sub.add_parser("check", help="check a routed board against the job's rules")
    c.add_argument("job")
    c.add_argument("board", nargs="?", help="board to check (default: the job's output)")
    c.add_argument("--report", help="write the report to this file")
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
            s = route(job, workdir=a.work)
            if not a.no_check:
                rep = check(Job(a.job, board_override=a.board), job.output)
                print(rep.text())
                return 0 if rep.ok and not s["unrouted"] else 1
            return 0 if not s["unrouted"] else 1
        if a.cmd == "check":
            from .check import check
            job = Job(a.job)
            rep = check(job, a.board or job.output)
            txt = rep.text()
            print(txt)
            if a.report:
                open(a.report, "w").write(txt + "\n")
            return 0 if rep.ok else 1
        if a.cmd == "info":
            job = Job(a.job)
            print("board %s, routing layers %s, grid %.3f mm" % (job.board_path, ", ".join(job.layers), job.grid))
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
