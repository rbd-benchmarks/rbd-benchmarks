#!/usr/bin/env python3
"""Instructions per call of the timed loops, counted by valgrind callgrind (200 inputs).

Not upstream's instrument (LIKWID, hardware counters): callgrind simulates the program and
counts executed guest instructions between upstream's tic() and toc(). It does not know AVX-512,
so RobCoGen's library is the one compiled for Skylake by build_benches.sh.
"""
import glob
import os
import re
import subprocess
import sys
import tempfile

RBD = os.environ.get("RBD", "/opt/rbd")
N = 200
ALGS = ("RNEA", "CRBA", "ABA")


def count(cmd):
    with tempfile.TemporaryDirectory() as tmp:
        full = ["valgrind", "--tool=callgrind", "--collect-atstart=no", "--callgrind-out-file=" + tmp + "/cg"] + cmd
        run = subprocess.run(full, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=900, universal_newlines=True,
                             env=dict(os.environ, LD_LIBRARY_PATH=RBD + "/bin_cg/lib"))
        if run.returncode:
            raise RuntimeError("valgrind exit %d: %s" % (run.returncode, run.stdout[-600:]))
        totals = []
        for name in sorted(glob.glob(tmp + "/cg.*"), key=lambda n: int(n.rsplit(".", 1)[1])):
            with open(name) as f:
                text = f.read()
            if "Client Request" in text:
                totals.append(int(re.search(r"^(?:summary|totals): (\d+)", text, re.M).group(1)) / N)
        return totals


def main():
    libs = sys.argv[1].split(",") if len(sys.argv) > 1 else ["rbdl", "pinocchio", "robcogen"]
    res = {}
    for rob in ("iiwa", "hyq", "atlas"):
        for lib in libs:
            exe = RBD + "/bin_cg/" + lib
            try:
                if lib == "robcogen":
                    vals = [count(["%s_%s_%s" % (exe, rob, a.lower())])[0] for a in ALGS]
                elif lib == "rbdjl":
                    vals = count([exe, "-u", "%s/description/urdf/%s.urdf" % (RBD, rob), "-c",
                                  "%s/csv/rbdjl/%s_inputs.csv" % (RBD, rob)] + ([] if rob == "iiwa" else ["-f"]))
                else:
                    vals = count([exe, rob])
            except (RuntimeError, subprocess.TimeoutExpired) as err:
                print("%-6s %-10s not counted: %s" % (rob, lib, str(err)[:700]))
                continue
            res[rob, lib] = dict(zip(ALGS, vals))
            print("%-6s %-10s instructions per call: %s" % (
                rob, lib, "  ".join("%s %8.0f" % (a, v) for a, v in res[rob, lib].items())), flush=True)
    good = all((r, x) in res for r in ("iiwa", "hyq", "atlas") for x in ("rbdl", "pinocchio", "robcogen"))
    if good:
        def ratio(alg, rob, pick):
            return res[rob, "robcogen"][alg] / pick(v[alg] for (r, x), v in res.items() if r == rob and x != "robcogen")
        fwd = [ratio("ABA", r, min) for r in ("iiwa", "hyq", "atlas")]
        inv = [ratio("RNEA", r, max) for r in ("hyq", "atlas")]
        i1, i2 = max(fwd) <= 0.7, min(inv) >= 2
        print("I1 FD: RobCoGen / next lowest = %.2f %.2f %.2f: %s" % (tuple(fwd) + (i1,)))
        print("I2 ID, floating: RobCoGen / next highest = %.2f %.2f: %s" % (tuple(inv) + (i2,)))
        good = i1 and i2
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
