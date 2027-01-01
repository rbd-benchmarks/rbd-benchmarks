#!/usr/bin/env python3
"""Summarise a CSV of bench.py. Default: table and demo checks (ratios only).
With --paper: compare with the paper by the criterion fixed before the first run."""
import csv
import math
import statistics
import sys

ROBOTS, LIBS = ("iiwa", "hyq", "atlas"), ("rbdl", "pinocchio", "rbdjl", "robcogen")
ALGS = (("ABA", "FD"), ("CRBA", "MM"), ("RNEA", "ID"))
# us; text of the paper where given, otherwise read from Fig. 2 (error 0.1 us for FD and ID, 0.05 us for MM)
PAPER = {("ABA", "rbdl"): (1.9, 3.9, 9.2), ("ABA", "pinocchio"): (1.3, 3.2, 6.7), ("ABA", "rbdjl"): (2.6, 5.2, 15.3),
         ("ABA", "robcogen"): (1.1, 2.4, 5.9), ("CRBA", "rbdl"): (1.03, 2.30, 6.17),
         ("CRBA", "pinocchio"): (0.65, 1.24, 3.5), ("CRBA", "rbdjl"): (0.98, 2.20, 4.95),
         ("CRBA", "robcogen"): (0.6, 1.1, 3.54), ("RNEA", "rbdl"): (0.85, 1.56, 3.70),
         ("RNEA", "pinocchio"): (0.77, 1.5, 3.5), ("RNEA", "rbdjl"): (1.28, 2.43, 5.60),
         ("RNEA", "robcogen"): (0.6, 6.75, 15.96)}


def load(name):
    cells = {}
    with open(name) as f:
        for r in csv.DictReader(f):
            raw = float(r["ns"]) / 1000
            freq = (float(r["f_before"]) + float(r["f_after"])) / 2
            cells.setdefault((r["compiler"], r["alg"], r["library"], r["robot"]), []).append(
                (raw, raw * freq / 3.6, freq, float(r["cpu_wall"]), float(r["sibling_busy"]), float(r["load1"])))
    return cells


def main():
    cells, paper = load(sys.argv[1]), "--paper" in sys.argv
    med = {k: statistics.median(x[1] for x in v) for k, v in cells.items()}
    agree = total = 0
    print("us per call; t36 = time scaled from the measured frequency to 3.6 GHz; spread = (max-min)/median of t36")
    print("comp  alg robot library    raw med  raw min  t36 med  t36 min  spread  f GHz" + ("   paper  ratio" if paper else ""))
    for comp in ("clang", "gcc"):
        for alg, short in ALGS:
            for i, rob in enumerate(ROBOTS):
                for lib in LIBS:
                    v = cells.get((comp, alg, lib, rob))
                    if not v:
                        continue
                    raw, t36 = [x[0] for x in v], [x[1] for x in v]
                    m = statistics.median(t36)
                    line = "%-5s %-3s %-5s %-10s %7.3f  %7.3f  %7.3f  %7.3f  %5.1f%%  %.3f" % (
                        comp, short, rob, lib, statistics.median(raw), min(raw), m, min(t36),
                        100 * (max(t36) - min(t36)) / m, statistics.median(x[2] for x in v))
                    if paper and comp == "clang":
                        p, e = PAPER[alg, lib][i], 0.05 if alg == "CRBA" else 0.1
                        ok = 0.75 * (p - e) <= m <= 1.33 * (p + e)
                        agree, total = agree + ok, total + 1
                        line += "  %6.2f  %5.2f %s" % (p, m / p, "ok" if ok else "OUT")
                    print(line)
    have = [x for x in LIBS if ("clang", "ABA", x, "iiwa") in med]

    def c(alg, rob, lib, comp="clang"):
        return med[comp, alg, lib, rob]

    def others(alg, rob, lib):
        return [c(alg, rob, x) for x in have if x != lib]
    res = {
        "O1 FD: RobCoGen fastest, all robots": all(c("ABA", r, "robcogen") < min(others("ABA", r, "robcogen")) for r in ROBOTS),
        "O2 MM: RobCoGen fastest, iiwa and HyQ": all(
            c("CRBA", r, "robcogen") < min(others("CRBA", r, "robcogen")) for r in ("iiwa", "hyq")),
        "O4 ID: RobCoGen fastest, iiwa": c("RNEA", "iiwa", "robcogen") < min(others("RNEA", "iiwa", "robcogen")),
        "O5 ID: RobCoGen slowest by >= 2x, HyQ and Atlas": all(
            c("RNEA", r, "robcogen") >= 2 * max(others("RNEA", r, "robcogen")) for r in ("hyq", "atlas")),
        "O6 ID: Pinocchio fastest, HyQ and Atlas": all(
            c("RNEA", r, "pinocchio") < min(others("RNEA", r, "pinocchio")) for r in ("hyq", "atlas"))}
    rel = c("CRBA", "atlas", "robcogen") / c("CRBA", "atlas", "pinocchio") - 1
    first = c("CRBA", "atlas", "pinocchio") < min(others("CRBA", "atlas", "pinocchio"))
    print("O3 MM Atlas: RobCoGen %+.1f %% against Pinocchio: %s" % (
        100 * rel, "tie" if abs(rel) < 0.03 else "holds" if first and rel <= 0.15 else "does not hold"))
    for k, v in res.items():
        print("%s: %s" % (k, v))
    if ("gcc", "ABA", "rbdl", "iiwa") in med:
        def g(alg, rob, lib):
            return c(alg, rob, lib, "gcc") / c(alg, rob, lib)
        pin = [g("ABA", r, "pinocchio") for r in ROBOTS]
        rbdl = [g(a, r, "rbdl") for a, _ in ALGS for r in ROBOTS]
        same = [g(a, r, "robcogen") for a in ("ABA", "CRBA") for r in ROBOTS]
        inv = [g("RNEA", r, "robcogen") for r in ("hyq", "atlas")]
        geo = math.exp(statistics.mean(math.log(x) for x in rbdl))
        print("G1 Pinocchio FD, GCC/clang %s: %s" % (["%.2f" % x for x in pin], 1.25 <= statistics.mean(pin) <= 1.9))
        print("G2 RBDL, GCC/clang (FD, MM, ID x 3) %s geo mean %.2f: %s" % (["%.2f" % x for x in rbdl], geo, geo > 1.05))
        print("G3 RobCoGen FD, MM, GCC/clang %s: %s" % (["%.2f" % x for x in same], all(0.85 <= x <= 1.15 for x in same)))
        print("G4 RobCoGen ID HyQ, Atlas, GCC/clang %s: %s" % (["%.2f" % x for x in inv], all(0.45 <= x <= 0.75 for x in inv)))
    flat = [x for v in cells.values() for x in v]
    print("frequency %.2f-%.2f GHz, CPU/wall min %.3f, HT sibling busy median %.2f max %.2f, load %.1f-%.1f" % (
        min(x[2] for x in flat), max(x[2] for x in flat), min(x[3] for x in flat),
        statistics.median(x[4] for x in flat), max(x[4] for x in flat), min(x[5] for x in flat), max(x[5] for x in flat)))
    if paper:
        print("cells in tolerance: %d of %d" % (agree, total))
        return 0
    # demo: only the large effects, which survive a busy machine
    return 0 if res["O1 FD: RobCoGen fastest, all robots"] and res["O5 ID: RobCoGen slowest by >= 2x, HyQ and Atlas"] else 1


if __name__ == "__main__":
    sys.exit(main())
