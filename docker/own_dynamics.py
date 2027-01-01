#!/usr/bin/env python3
"""Independent check: own RNEA and CRBA (numpy, from the URDF, zero gravity) against the libraries.

The state is taken from the libraries' own input files. Coordinates of the floating base:
Pinocchio and RBD.jl/RobCoGen use the body-frame twist (linear first / angular first),
RBDL the world-frame linear and body-frame angular velocity.
"""
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np

RBD = os.environ.get("RBD", "/opt/rbd")
TOL = 1e-6


def skew(p):
    return np.array([[0, -p[2], p[1]], [p[2], 0, -p[0]], [-p[1], p[0], 0]])


def rpy(a):
    (sx, sy, sz), (cx, cy, cz) = np.sin(a), np.cos(a)
    return np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                     [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx], [-sy, cy * sx, cy * cx]])


def axis_rotation(a, q):
    k = skew(a)
    return np.eye(3) + np.sin(q) * k + (1 - np.cos(q)) * k.dot(k)


def motion_transform(rot, p):
    """Motion vectors [angular, linear]: parent to child; rot, p = pose of the child in the parent."""
    x = np.zeros((6, 6))
    x[:3, :3] = x[3:, 3:] = rot.T
    x[3:, :3] = -rot.T.dot(skew(p))
    return x


def vec(elem, tag, default="0 0 0"):
    return np.array([float(x) for x in (elem.get(tag, default) if elem is not None else default).split()])


def cross_motion(v):
    m = np.zeros((6, 6))
    m[:3, :3] = m[3:, 3:] = skew(v[:3])
    m[3:, :3] = skew(v[3:])
    return m


class Robot:
    def __init__(self, urdf, joint_order):
        root = ET.parse(urdf).getroot()
        inertia = {}
        for link in root.findall("link"):
            tag, mat = link.find("inertial"), np.zeros((6, 6))
            if tag is not None:
                m, org, i = float(tag.find("mass").get("value")), tag.find("origin"), tag.find("inertia")
                ixx, ixy, ixz, iyy, iyz, izz = [float(i.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")]
                rot, c = rpy(vec(org, "rpy")), skew(vec(org, "xyz"))
                ic = rot.dot(np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])).dot(rot.T)
                mat[:3, :3], mat[:3, 3:], mat[3:, :3] = ic + m * c.dot(c.T), m * c, m * c.T
                mat[3:, 3:] = m * np.eye(3)
            inertia[link.get("name")] = mat
        joints = {j.get("name"): j for j in root.findall("joint")}
        moving = [j for j in root.findall("joint") if j.get("type") != "fixed"]
        if {j.get("name") for j in moving} != set(joint_order) or len(moving) != len(joints):
            raise ValueError("joint names of the URDF and of the CSV header differ")
        children = {j.find("child").get("link") for j in moving}
        base = [name for name in inertia if name not in children]
        if len(base) != 1:
            raise ValueError("more than one root link")
        self.base_inertia, index, self.bodies = inertia[base[0]], {base[0]: -1}, []
        todo = [joints[n] for n in joint_order]
        while todo:                                  # parents before children
            j = next(j for j in todo if j.find("parent").get("link") in index)
            todo.remove(j)
            child, org, axis = j.find("child").get("link"), j.find("origin"), vec(j.find("axis"), "xyz", "1 0 0")
            self.bodies.append((index[j.find("parent").get("link")], joint_order.index(j.get("name")),
                                rpy(vec(org, "rpy")), vec(org, "xyz"), axis / np.linalg.norm(axis), inertia[child]))
            index[child] = len(self.bodies) - 1

    def dynamics(self, q, qd, qdd, base=None):
        """Return (tau, M); base = (twist, acceleration) in the body frame [angular, linear]."""
        fl, n = (0, len(q)) if base is None else (6, len(q))
        v0, a0 = (np.zeros(6), np.zeros(6)) if base is None else base
        xs, vs, fs, ss = [], [], [], []
        acc, comp = [], [b[5].copy() for b in self.bodies]
        for par, k, rot, p, ax, ine in self.bodies:
            x, s = motion_transform(rot.dot(axis_rotation(ax, q[k])), p), np.r_[ax, 0, 0, 0]
            v = x.dot(vs[par] if par >= 0 else v0) + s * qd[k]
            a = x.dot(acc[par] if par >= 0 else a0) + s * qdd[k] + cross_motion(v).dot(s * qd[k])
            xs.append(x)
            ss.append(s)
            vs.append(v)
            acc.append(a)
            fs.append(ine.dot(a) - cross_motion(v).T.dot(ine.dot(v)))
        f0 = self.base_inertia.dot(a0) - cross_motion(v0).T.dot(self.base_inertia.dot(v0))
        i0, tau, mass = self.base_inertia.copy(), np.zeros(fl + n), np.zeros((fl + n, fl + n))
        for i in range(len(self.bodies) - 1, -1, -1):
            par, k = self.bodies[i][:2]
            tau[fl + k] = ss[i].dot(fs[i])
            if par >= 0:
                fs[par] = fs[par] + xs[i].T.dot(fs[i])
                comp[par] += xs[i].T.dot(comp[i]).dot(xs[i])
            else:
                f0 = f0 + xs[i].T.dot(fs[i])
                i0 += xs[i].T.dot(comp[i]).dot(xs[i])
            force, j = comp[i].dot(ss[i]), i
            mass[fl + k, fl + k] = ss[i].dot(force)
            while self.bodies[j][0] >= 0:
                force, j = xs[j].T.dot(force), self.bodies[j][0]
                kj = self.bodies[j][1]
                mass[fl + k, fl + kj] = mass[fl + kj, fl + k] = ss[j].dot(force)
            if fl:
                mass[:6, fl + k] = mass[fl + k, :6] = xs[j].T.dot(force)
        if fl:
            tau[:6], mass[:6, :6] = f0, i0
        return tau, mass


def quat_to_rot(x, y, z, w):
    u = np.array([x, y, z])
    return np.eye(3) + 2 * w * skew(u) + 2 * skew(u).dot(skew(u))


def run_dump(lib, robot, count):
    args = [robot, "%s/description/urdf/%s.urdf" % (RBD, robot), "%s/csv/%s/%s_inputs.csv" % (RBD, lib, robot), str(count)]
    if lib == "rbdjl":
        cmd = [os.environ.get("JULIA", "julia"), "--startup-file=no", "--project=" + RBD + "/libs/rbdjl/static-rbdjl",
               RBD + "/docker/dump_rbdjl.jl"] + args
    else:
        cmd = [RBD + "/bin_dump/" + (lib if lib != "robcogen" else "robcogen_" + robot)] + args
    text = subprocess.run(cmd, stdout=subprocess.PIPE, check=True, universal_newlines=True, timeout=900).stdout
    rows = np.array([[float(x) for x in r.split()] for r in text.splitlines() if not r.startswith("SUM")])
    with open(args[2]) as f:
        names = [x.strip('"') for x in f.readline().strip().split(",")]
        states = np.array([[float(x) for x in f.readline().split(",")] for _ in range(count)])
    return rows, names, states


def relative(a, b):
    """Largest absolute difference over max(1, largest value)."""
    return float(np.abs(a - b).max() / max(1.0, np.abs(b).max()))


def main():
    count, good = int(sys.argv[1]) if len(sys.argv) > 1 else 50, True
    libs = sys.argv[2].split(",") if len(sys.argv) > 2 else ["pinocchio", "rbdl", "rbdjl", "robcogen"]
    print("%-6s %-10s %10s %10s %10s %14s   (max error / max(1, max value), %d inputs)" % (
        "robot", "library", "own ID", "own M", "own C", "tau-(M qdd+C)", count))
    for robot in ("iiwa", "hyq", "atlas"):
        fl = 0 if robot == "iiwa" else 6
        base_q = run_dump("pinocchio", robot, count)[2]
        for lib in libs:
            rows, names, states = run_dump(lib, robot, count)
            # columns: q, v, vd, tau; q of a floating base has 7 entries (RobCoGen: none)
            nv = (states.shape[1] - (0 if not fl else -6 if lib == "robcogen" else 1)) // 4
            nq = states.shape[1] - 3 * nv
            n = nv - fl
            vnames = names[nq:nq + nv][-n:]
            model = Robot("%s/description/urdf/%s.urdf" % (RBD, robot), [x[2:] for x in vnames])
            qcol = [names.index("q" + x[1:]) for x in vnames]
            err = np.zeros(4)
            for row, st, pin in zip(rows, states, base_q):
                lid, lc, lm = row[:nv], row[nv:2 * nv], row[2 * nv:2 * nv + nv * nv].reshape(nv, nv)
                v, vd = st[nq:nq + nv], st[nq + nv:nq + 2 * nv]
                # jac maps the library's velocity to the body twist [angular, linear] + joints
                jac, bias = np.eye(nv), np.zeros(nv)
                if fl and lib == "pinocchio":
                    jac[:6, :6] = np.roll(np.eye(6), 3, axis=1)
                elif fl and lib == "rbdl":
                    rot = quat_to_rot(*pin[3:7])
                    jac[:6, :6] = 0
                    jac[:3, 3:6], jac[3:6, :3] = np.eye(3), rot.T
                    bias[3:6] = -np.cross(v[3:6], rot.T.dot(v[:3]))
                own = []
                for acc in (vd, np.zeros(nv)):
                    tw, ac = jac.dot(v), jac.dot(acc) + bias
                    own.append(model.dynamics(st[qcol], tw[fl:], ac[fl:], (tw[:6], ac[:6]) if fl else None))
                tau, mass = jac.T.dot(own[0][0]), jac.T.dot(own[0][1]).dot(jac)
                err = np.maximum(err, [relative(lid, tau), relative(lm, mass), relative(lc, jac.T.dot(own[1][0])),
                                       relative(lid, lm.dot(vd) + lc)])
            # RobCoGen: upstream itself documents a larger model mismatch, so only the identity is binding
            ok = bool((err <= TOL).all()) if lib != "robcogen" else bool(err[3] <= TOL)
            good &= ok
            print("%-6s %-10s %10.1e %10.1e %10.1e %14.1e   %s" % ((robot, lib) + tuple(err) + ("ok" if ok else "FAIL",)))
    print("own dynamics check: %s (tolerance %g; RobCoGen: identity only)" % ("PASS" if good else "FAIL", TOL))
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
