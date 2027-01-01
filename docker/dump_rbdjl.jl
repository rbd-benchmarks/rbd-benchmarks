# Same dump as dump.cc for RigidBodyDynamics.jl: julia --project=... dump_rbdjl.jl robot urdf csv N
using RigidBodyDynamics, DelimitedFiles, LinearAlgebra
robot, urdf, csv, N = ARGS[1], ARGS[2], ARGS[3], parse(Int, ARGS[4])
mechanism = parse_urdf(urdf; root_joint_type = robot == "iiwa" ? Fixed{Float64}() : QuaternionFloating{Float64}())
remove_fixed_tree_joints!(mechanism)
mechanism.gravitational_acceleration = zero(mechanism.gravitational_acceleration)
state, result = MechanismState(mechanism), DynamicsResult(mechanism)
nq, nv = num_positions(state), num_velocities(state)
open(csv) do io
    readline(io)
    for _ in 1:N
        x = parse.(Float64, split(readline(io), ','))
        q, v, vd, tau = x[1:nq], x[nq+1:nq+nv], x[nq+nv+1:nq+2nv], x[nq+2nv+1:end]
        set_configuration!(state, q); set_velocity!(state, v)
        acc = copyto!(similar(velocity(state)), vd)
        id = inverse_dynamics(state, acc)
        c = inverse_dynamics(state, fill!(similar(acc), 0.0))
        M = Matrix(Symmetric(mass_matrix(state)))
        dynamics!(result, state, tau)
        println(join(Iterators.flatten((id, c, M, result.v̇, tau, vd)), ' '))
    end
end
