// Independent dump of each library's results for the first N rows of its own input file.
// Output per row: ID(q,v,vd) | C = ID(q,v,0) | M (row-major, full) | FD(q,v,tau) | tau input | vd input
// The last line holds the sums of all ID and all FD outputs. Gravity is zero, as in the benchmark.
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#ifdef USE_PINOCCHIO
#include "pinocchio/algorithm/aba.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/parsers/urdf.hpp"
#endif
#ifdef USE_RBDL
#include <rbdl/rbdl.h>
#include <rbdl/addons/urdfreader/urdfreader.h>
#endif
#ifdef USE_ROBCOGEN
#include <declarations.h>
#include <forward_dynamics.h>
#include <inertia_properties.h>
#include <inverse_dynamics.h>
#include <jsim.h>
#include <transforms.h>
#endif
typedef Eigen::VectorXd Vec;
typedef Eigen::MatrixXd Mat;

int main(int argc, char **argv)
{
    if (argc != 5) { std::cerr << "usage: dump robot urdf csv N\n"; return 2; }
    const std::string robot = argv[1], urdf = argv[2];
    const bool floating = robot != "iiwa";
    std::ifstream in(argv[3]);
    const long count = std::atol(argv[4]);
#ifdef USE_PINOCCHIO
    pinocchio::Model model;
    if (floating) pinocchio::urdf::buildModel(urdf, pinocchio::JointModelFreeFlyer(), model);
    else pinocchio::urdf::buildModel(urdf, model);
    model.gravity.setZero();
    pinocchio::Data data(model);
    const int nq = model.nq, nv = model.nv;
#endif
#ifdef USE_RBDL
    RigidBodyDynamics::Model model;
    if (!RigidBodyDynamics::Addons::URDFReadFromFile(urdf.c_str(), &model, floating, false)) return 3;
    model.gravity.setZero();
    const int nq = model.q_size, nv = model.qdot_size;
#endif
#ifdef USE_ROBCOGEN
    using namespace iit::ROBOT_NAMESPACE;
    const int nj = JointSpaceDimension, nq = nj, nv = nj + 6 * FLOATING;
    ForceTransforms ft; MotionTransforms mt; dyn::InertiaProperties ip;
    dyn::InverseDynamics invdyn(ip, mt); dyn::ForwardDynamics fwddyn(ip, mt); dyn::JSIM jsim(ip, ft);
#endif
    std::string line, cell;
    std::getline(in, line);
    std::cout.precision(17);
    double sum_id = 0, sum_fd = 0;
    for (long i = 0; i < count && std::getline(in, line); ++i) {
        std::vector<double> x; std::stringstream ss(line);
        while (std::getline(ss, cell, ',')) x.push_back(std::atof(cell.c_str()));
        if ((int)x.size() != nq + 3 * nv) { std::cerr << "bad row\n"; return 4; }
        const Vec q = Eigen::Map<Vec>(&x[0], nq), v = Eigen::Map<Vec>(&x[nq], nv);
        const Vec vd = Eigen::Map<Vec>(&x[nq + nv], nv), tau = Eigen::Map<Vec>(&x[nq + 2 * nv], nv);
        const Vec zero = Vec::Zero(nv);
        Vec id(nv), c(nv), fd(nv); Mat M = Mat::Zero(nv, nv);
#ifdef USE_PINOCCHIO
        id = pinocchio::rnea(model, data, q, v, vd);
        c = pinocchio::rnea(model, data, q, v, zero);
        pinocchio::crba(model, data, q);
        M = data.M.triangularView<Eigen::Upper>();
        M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();
        fd = pinocchio::aba(model, data, q, v, tau);
#endif
#ifdef USE_RBDL
        RigidBodyDynamics::InverseDynamics(model, q, v, vd, id);
        RigidBodyDynamics::InverseDynamics(model, q, v, zero, c);
        RigidBodyDynamics::CompositeRigidBodyAlgorithm(model, q, M);
        RigidBodyDynamics::ForwardDynamics(model, q, v, tau, fd);
#endif
#ifdef USE_ROBCOGEN
        const JointState jq = q, jv = v.tail(nj), jvd = vd.tail(nj), jtau = tau.tail(nj);
        JointState out, zj = JointState::Zero();
#if FLOATING
        const iit::rbd::VelocityVector g = iit::rbd::VelocityVector::Zero();
        const iit::rbd::VelocityVector bv = v.head(6), ba = vd.head(6);
        iit::rbd::VelocityVector acc; iit::rbd::ForceVector w;
        invdyn.id_fully_actuated(w, out, g, bv, ba, jq, jv, jvd); id << w, out;
        invdyn.id_fully_actuated(w, out, g, bv, g, jq, jv, zj); c << w, out;
        fwddyn.fd(out, acc, bv, g, jq, jv, jtau); fd << acc, out;
#else
        invdyn.id(out, jq, jv, jvd); id = out;
        invdyn.id(out, jq, jv, zj); c = out;
        fwddyn.fd(out, jq, jv, jtau); fd = out;
#endif
        jsim.update(jq); M = jsim;
#endif
        sum_id += id.sum(); sum_fd += fd.sum();
        if (i >= 200) continue;
        for (int k = 0; k < nv; ++k) std::cout << id[k] << ' ';
        for (int k = 0; k < nv; ++k) std::cout << c[k] << ' ';
        for (int r = 0; r < nv; ++r) for (int k = 0; k < nv; ++k) std::cout << M(r, k) << ' ';
        for (int k = 0; k < nv; ++k) std::cout << fd[k] << ' ';
        for (int k = 0; k < nv; ++k) std::cout << tau[k] << ' ';
        for (int k = 0; k < nv; ++k) std::cout << vd[k] << (k + 1 < nv ? ' ' : '\n');
    }
    std::cout << "SUM " << sum_id << ' ' << sum_fd << std::endl;
    return 0;
}
