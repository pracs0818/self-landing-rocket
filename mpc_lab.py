import numpy as np
import cvxpy as cp
from scipy.linalg import solve_discrete_are
import matplotlib.pyplot as plt

MASS = 1.0
DT = 0.01
SIMULATION_TIME = 10.0

INITIAL_POSITION = 5.0
INITIAL_VELOCITY = 0.0

Q_REF = 0.0

U_MIN = -2.0
U_MAX = 2.0

N = 50

A = np.array([
    [0, 1],
    [0, 0]
])

B = np.array([
    [0],
    [1/MASS]
])

Q = np.diag([4.0, 1.0])
R = np.array([[1.0]])

def dicrete_matrices(A, B, Q, R):

    Ad = np.eye(A.shape[0]) + A * DT

    Bd = B * DT

    Qd = Q * DT

    Rd = R * DT

    return Ad, Bd, Qd, Rd

def build_mpc_problem(Ad, Bd, Qd, Rd, P, N):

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

    cost += cp.quad_form(x[:, N], P)
    problem = cp.Problem(
        cp.Minimize(cost),
        constraints
    )

    return problem, x, u, x_init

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

    return u.value[0, 0]

def dynamics(state, force):

    x = state
    x_dot = np.zeros_like(state, dtype=float)
    x_dot[0] = x[1]
    x_dot[1] = force/MASS

    return x_dot

def saturate(force):

    return np.clip(force, U_MIN, U_MAX)

def simulate(controller, use_saturation):

    state = np.array([
        INITIAL_POSITION,
        INITIAL_VELOCITY
    ], dtype=float)

    num_steps = int(SIMULATION_TIME / DT)

    time_history = [0.0]
    state_history = [state.copy()]

    commanded_force_history = []
    applied_force_history = []

    for k in range(num_steps):

        commanded_force = controller(state)

        if use_saturation:
            applied_force = saturate(commanded_force)
        else:
            applied_force = commanded_force

        # 3. Calculate state derivative

        x_dot = dynamics(state, applied_force)

        # 4. Update state using Euler integration

        state += x_dot * DT

        # 5. Calculate current time
        
        time = (k + 1)*DT

        # 6. Append data to histories
        commanded_force_history.append(commanded_force)
        applied_force_history.append(applied_force)
        state_history.append(state.copy())
        time_history.append(time)

    return {
    "time": np.array(time_history),
    "state": np.array(state_history),
    "commanded_force": np.array(commanded_force_history),
    "applied_force": np.array(applied_force_history)
    }
def calculate_cost(results, Q, R):

    states = results["state"]
    inputs = results["applied_force"]

    total_cost = 0.0

    for k in range(len(inputs)):

        state_cost = states[k].T @ Q @ states[k]
        input_cost = R[0, 0] * inputs[k]**2

        total_cost += (state_cost + input_cost) * DT

    return total_cost

def plot_results(mpc_results):

    fig, axs = plt.subplots(3, 1, figsize=(12,8))

    axs[0].plot(
    mpc_results["time"],
    mpc_results["state"][:, 0],
    )

    axs[0].set_title("Position vs Time")
    axs[0].set_xlabel("Time (s)")
    axs[0].set_ylabel("Position (m)")
    axs[0].legend()
    axs[0].grid(True)

    axs[1].plot(
        mpc_results["time"],
        mpc_results["state"][:, 1],
        )

    axs[1].set_title("Velocity vs Time")
    axs[1].set_xlabel("Time (s)")
    axs[1].set_ylabel("Velocity (m/s)")
    axs[1].legend()
    axs[1].grid(True)

    axs[2].plot(
            mpc_results["time"][:-1],
            mpc_results["applied_force"][:],
            )

    axs[2].set_title("Applied Force vs Time")
    axs[2].set_xlabel("Time (s)")
    axs[2].set_ylabel("Applied Force (N)")
    axs[2].legend()
    axs[2].grid(True)

    plt.tight_layout()
    plt.show()

Ad, Bd, Qd, Rd = dicrete_matrices(A, B, Q, R)
P = solve_discrete_are(Ad, Bd, Qd, Rd)

problem, x, u, x_init = build_mpc_problem(
    Ad, Bd, Qd, Rd, P, N
)

x_init.value = np.array([5.0, 0.0])

problem.solve(
    solver=cp.CLARABEL,
)

print("Solver status:", problem.status)
print("Optimal cost:", problem.value)
print("First control input:", u.value[:, 0])
print("Terminal predicted state:", x.value[:, -1])

mpc_results = simulate(
    mpc_controller,
    use_saturation=False
)

plot_results(mpc_results)

mpc_cost = calculate_cost(mpc_results, Q, R)

print("Total closed-loop MPC cost:", mpc_cost)

print("Minimum position:",
      np.min(mpc_results["state"][:, 0]))

print("Final state:",
      mpc_results["state"][-1])

print("MPC cost:",
      calculate_cost(mpc_results, Q, R))
