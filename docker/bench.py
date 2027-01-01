#!/usr/bin/env python3
"""Run upstream's timing binaries in non-consecutive passes and write one CSV row per measurement.

Columns: pass, compiler, library, robot, algorithm, raw ns per call, frequency before
and after the timed section (GHz), thread CPU / wall time, busy share of the sibling
hardware thread, load average. See freqshim.c for the frequency measurement.
"""
import argparse
import csv
import os
import re
import subprocess
import sys
import tempfile

RBD = os.environ.get("RBD", "/opt/rbd")
GCC = os.environ.get("RBD_GCC", "/opt/rbd-gcc")
ROBOTS = ("iiwa", "hyq", "atlas")


def jobs(bindir):
    """Commands in the order of upstream's run_all_time.sh."""
    out = []
    for comp, tree in (("clang", RBD), ("gcc", GCC)):
        path = os.path.join(tree, bindir)
        for lib in ("rbdl", "pinocchio", "rbdjl", "robcogen"):
            if lib == "rbdjl" and comp == "gcc":
                continue
            for rob in ROBOTS:
                if lib == "robcogen":
                    cmds = [[os.path.join(path, "robcogen_%s_%s" % (rob, alg))] for alg in ("rnea", "crba", "aba")]
                elif lib == "rbdjl":
                    cmds = [[os.path.join(path, lib), "-u", "%s/description/urdf/%s.urdf" % (RBD, rob),
                             "-c", "%s/csv/rbdjl/%s_inputs.csv" % (RBD, rob)] + ([] if rob == "iiwa" else ["-f"])]
                else:
                    cmds = [[os.path.join(path, lib), rob]]
                out += [(comp, lib, rob, cmd) for cmd in cmds]
    return sorted(out, key=lambda j: ("rbdl", "pinocchio", "rbdjl", "robcogen").index(j[1]))


def cpu_times(cpu):
    with open("/proc/stat") as f:
        for line in f:
            if line.startswith("cpu%d " % cpu):
                v = [int(x) for x in line.split()[1:9]]
                return sum(v), v[3] + v[4]
    return 0, 0


def sibling(cpu):
    with open("/sys/devices/system/cpu/cpu%d/topology/thread_siblings_list" % cpu) as f:
        sib = [int(x) for x in re.split("[,-]", f.read().strip())]
    return next((s for s in sib if s != cpu), cpu)


def main():
    par = argparse.ArgumentParser()
    par.add_argument("--bindir", default="bin_time")
    par.add_argument("--passes", type=int, default=10)
    par.add_argument("--out", required=True)
    args = par.parse_args()
    cpu = sorted(os.sched_getaffinity(0))[0]
    sib = sibling(cpu)
    with open(args.out, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow("pass compiler library robot alg ns f_before f_after cpu_wall sibling_busy load1".split())
        for num in range(1, args.passes + 1):
            for comp, lib, rob, cmd in jobs(args.bindir):
                with tempfile.NamedTemporaryFile("r") as log:
                    env = dict(os.environ, LD_PRELOAD=RBD + "/docker/freqshim.so", FREQ_LOG=log.name)
                    t0 = cpu_times(sib)
                    run = subprocess.run(["taskset", "-c", str(cpu)] + cmd, env=env, timeout=600,
                                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
                    t1 = cpu_times(sib)
                    freq = [line.split() for line in log.read().splitlines()]
                times = re.findall(r"^(RNEA|CRBA|ABA) *= *\t*([\d.e+-]+) ns", run.stdout, re.M)
                if run.returncode or not times or len(times) != len(freq):
                    sys.exit("%s failed (exit %d, %d times, %d sections):\n%s" % (
                        cmd, run.returncode, len(times), len(freq), run.stdout[-1500:]))
                busy = 1 - (t1[1] - t0[1]) / max(1, t1[0] - t0[0])
                for (alg, ns), (before, after, wall, used) in zip(times, freq):
                    out.writerow([num, comp, lib, rob, alg, ns, before, after, "%.4f" % (float(used) / float(wall)),
                                  "%.3f" % busy, "%.2f" % os.getloadavg()[0]])
                f.flush()
            print("pass %d/%d done, load %.2f" % (num, args.passes, os.getloadavg()[0]), flush=True)


if __name__ == "__main__":
    main()
