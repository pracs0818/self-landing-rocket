import numpy as np
from config import *
from scipy.linalg import solve_discrete_are 
import cvxpy as cp


A = np.array([
    [0, 1],
    [0, 0]
])

B = np.array([
    [0],
    [1/MASS]
])

Q = np.array([
    [4, 0],
    [0, 3]
])

R = np.array([[1]])

DT = 0.01

def pd_controller(state, target_state):

    z, v = state
    z_ref, v_ref = target_state

    # Calculate altitude error
    p_error = z_ref - z

    # Calculate velocity error
    v_error = v_ref - v

    # Calculate gravity compensation
    g_comp = MASS * GRAVITY

    # Calculate commanded thrust
    thrust = g_comp + KP * p_error + KD * v_error

    # Apply actuator limits using np.clip()
    thrust = np.clip(thrust, MIN_THRUST, MAX_THRUST)

    return thrust

def discretize_system(A, B, Q, R, dt):

    Ad = np.eye(A.shape[0]) + A * dt

    Bd = B * dt

    Qd = Q * dt
    Rd = R * dt

    return Ad, Bd, Qd, Rd

def discrete_lqr(Ad, Bd, Qd, Rd):

    Pd = solve_discrete_are(Ad, Bd, Qd, Rd)

    Kd = np.linalg.inv(Rd + Bd.T @ Pd @ Bd) @ Bd.T @ Pd @ Ad

    eigenvalues = np.linalg.eigvals(Ad - Bd @ Kd)

    return Pd, Kd, eigenvalues

Ad, Bd, Qd, Rd = discretize_system(A, B, Q, R, DT)

Pd, Kd, discrete_eigenvalues = discrete_lqr(Ad, Bd, Qd, Rd)

def lqr_controller(state, target_state):

    z, v = state
    z_ref, v_ref = target_state

    # Calculate altitude error
    p_error = z_ref - z

    # Calculate velocity error
    v_error = v_ref - v

    commanded_thrust = MASS*GRAVITY + Kd @ [p_error, v_error]

    thrust = np.clip(commanded_thrust, MIN_THRUST, MAX_THRUST)

    return thrust.item()

def build_mpc_problem(Ad, Bd, Qd, Rd, Pd, N):

    x = cp.Variable((2, N + 1))
    u = cp.Variable((1, N))

    x_init = cp.Parameter(2)

    constraints = [x[:, 0] == x_init]

    cost = 0.0

    for k in range(N):

        constraints.append(x[:, k + 1] == Ad @ x[:, k] + Bd @ u[:, k])

        constraints.append(x[0, k + 1] >= 0.0)

        constraints.append(u[:, k] >= U_MIN)

        constraints.append(u[:, k] <= U_MAX)

        cost += cp.quad_form(x[:, k], Qd)

        cost += cp.quad_form(u[:, k], Rd)

    cost += cp.quad_form(x[:, N], Pd)
    problem = cp.Problem(
        cp.Minimize(cost),
        constraints
    )

    return problem, x, u, x_init

problem, x, u, x_init = build_mpc_problem(
    Ad, Bd, Qd, Rd, Pd, N
)

def mpc_controller(state):

    x_init.value = state

    problem.solve(
    solver=cp.CLARABEL,
)

    if problem.status not in [
    cp.OPTIMAL,
    cp.OPTIMAL_INACCURATE
    ]:
        print("Solver status:", problem.status)
        print("Position:", state[0])
        print("Velocity:", state[1])

        raise RuntimeError("MPC optimization failed")

    return u.value[0, 0] + MASS * GRAVITY

def mpc(state, target_state):
    return mpc_controller(state)


if __name__ == "__main__":

    target = np.array([0.0, 0.0])

    test_states = [
        np.array([0.0, 0.0]),
        np.array([10.0, 0.0]),
        np.array([10.0, -15.0]),
        np.array([1.0, -1.0])
    ]

    for state in test_states:
        thrust = mpc_controller(state)
        print(f"State: {state}, Thrust: {thrust:.2f} N")