import numpy as np
import matplotlib.pyplot as plt
from scipy.linalg import solve_continuous_are, solve_discrete_are 

MASS = 1.0
DT = 0.01

SIMULATION_TIME = 10.0

KP = 4.0
KD = 4.0

U_MIN = -2.0
U_MAX = 2.0

Q_REF = 0.0

INITIAL_POSITION = 5.0
INITIAL_VELOCITY = 0.0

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
    [0, 1]
])

R = np.array([[1]])

def dynamics(state, force):

    x = state
    x_dot = np.zeros_like(state, dtype=float)
    x_dot[0] = x[1]
    x_dot[1] = force/MASS

    return x_dot

def saturate(force):

    return np.clip(force, U_MIN, U_MAX)

def pd_controller(state):

    q, v = state

    error = Q_REF - q

    error_dot = -v

    force = KP*error + KD*error_dot

    return force

def continuous_lqr(A, B, Q, R):

    P = solve_continuous_are(A, B, Q, R)

    K = np.linalg.inv(R) @ B.T @P

    eigenvalues = np.linalg.eigvals((A - B @ K))

    return P, K, eigenvalues
def lqr_controller(state, K):

    x_ref = np.array([Q_REF, 0.0]) 

    error = state - x_ref
    
    force = -K @ error

    force = force.item()

    return force

P, K, eigenvalues = continuous_lqr(A, B, Q, R)

def lqr_policy(state):
    return lqr_controller(state, K)

def calculate_lqr_cost(results, Q, R):

    states = results["state"]
    inputs = results["applied_force"]

    total_cost = 0.0

    for i in range(len(inputs)):

        state_cost = states[i].T @ Q @ states[i]

        input_cost = R[0, 0] * inputs[i]**2

        total_cost += (state_cost + input_cost)*DT

    return total_cost

def discretize_system(A, B, Q, R, dt):

    Ad = np.eye(A.shape[0]) + A * DT

    Bd = B * DT

    Qd = Q * DT
    Rd = R * DT

    return Ad, Bd, Qd, Rd

def discrete_lqr(Ad, Bd, Qd, Rd):

    Pd = solve_discrete_are(Ad, Bd, Qd, Rd)

    Kd = np.linalg.inv(Rd + Bd.T @ Pd @ Bd) @ Bd.T @ Pd @ Ad

    eigenvalues = np.linalg.eigvals(Ad - Bd @ Kd)

    return Pd, Kd, eigenvalues

def discrete_lqr_policy(state):
    return lqr_controller(state, Kd)

def calculate_terminal_cost(results, P):

    x_final = results["state"][-1]

    terminal_cost = x_final.T @ P @ x_final

    return terminal_cost

Ad, Bd, Qd, Rd = discretize_system(A, B, Q, R, DT)

Pd, Kd, discrete_eigenvalues = discrete_lqr(
    Ad, Bd, Qd, Rd
)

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

def plot_results(unconstrained, constrained):

    fig, axs = plt.subplots(2, 2, figsize=(12,8))

    axs[0, 0].plot(
    unconstrained["time"],
    unconstrained["state"][:, 0],
    label="Unconstrained"
    )

    axs[0, 0].plot(
        constrained["time"],
        constrained["state"][:, 0],
        label="Constrained"
    )

    axs[0, 0].set_title("Position vs Time")
    axs[0, 0].set_xlabel("Time (s)")
    axs[0, 0].set_ylabel("Position (m)")
    axs[0, 0].legend()
    axs[0, 0].grid(True)

    axs[0, 1].plot(
        unconstrained["time"],
        unconstrained["state"][:, 1],
        label="Unconstrained"
        )
    
    axs[0, 1].plot(
        constrained["time"],
        constrained["state"][:, 1],
        label="Constrained"
    )

    axs[0, 1].set_title("Velocity vs Time")
    axs[0, 1].set_xlabel("Time (s)")
    axs[0, 1].set_ylabel("Velocity (m)")
    axs[0, 1].legend()
    axs[0, 1].grid(True)

    axs[1, 0].plot(
            unconstrained["time"][:-1],
            unconstrained["commanded_force"][:],
            label="Unconstrained"
            )
        
    axs[1, 0].plot(
        constrained["time"][:-1],
        constrained["commanded_force"][:],
        label="Constrained"
    )

    axs[1, 0].set_title("Commanded Force vs Time")
    axs[1, 0].set_xlabel("Time (s)")
    axs[1, 0].set_ylabel("Commanded Force (N)")
    axs[1, 0].legend()
    axs[1, 0].grid(True)

    axs[1, 1].plot(
                unconstrained["time"][:-1],
                unconstrained["applied_force"][:],
                label="Unconstrained"
                )
            
    axs[1, 1].plot(
        constrained["time"][:-1],
        constrained["applied_force"][:],
        label="Constrained"
    )

    axs[1, 1].set_title("Applied Force vs Time")
    axs[1, 1].set_xlabel("Time (s)")
    axs[1, 1].set_ylabel("Applied Force (N)")
    axs[1, 1].axhline(U_MAX, color="red", linestyle="--")
    axs[1, 1].axhline(U_MIN, color="red", linestyle="--")
    axs[1, 1].legend()
    axs[1, 1].grid(True)

    plt.tight_layout()
    plt.show()

def calculate_metrics(results):

    time = results["time"]
    position = results["state"][:, 0]
    velocity = results["state"][:, 1]

    commanded_force = results["commanded_force"]
    applied_force = results["applied_force"]

    peak_speed = np.max(np.abs(velocity))

    control_effort = np.sum(applied_force**2)*DT

    saturated = ~np.isclose(commanded_force, applied_force)

    N_saturated = 0
    N_total = len(saturated)

    for i in range(N_total):

        if saturated[i]:
            N_saturated +=1

    saturation_percentage = N_saturated * 100/ N_total

    tolerance = 0.02 * abs(INITIAL_POSITION - Q_REF)

    position_error = position - Q_REF

    outside_band = np.where(
        np.abs(position_error) > tolerance
    )[0]

    if len(outside_band) == 0.0:

        settling_time = 0.0

    elif outside_band[-1] == len(position_error) - 1:

        settling_time = np.inf

    else:
        settling_time = time[outside_band[-1] + 1]

    overshoot_percentage = max(0, Q_REF - np.min(position)) * 100 / np.abs(position[0] - Q_REF)

    return {
    "peak_speed": peak_speed,
    "control_effort": control_effort,
    "saturation_percentage": saturation_percentage,
    "settling_time": settling_time,
    "overshoot_percentage": overshoot_percentage
}


pd_constrained = simulate(pd_controller, use_saturation=True)
pd_unconstrained = simulate(pd_controller, use_saturation=False)

lqr_constrained = simulate(lqr_policy, use_saturation=True)
lqr_unconstrained = simulate(lqr_policy, use_saturation=False)

dlqr_unconstrained = simulate(discrete_lqr_policy, False)
dlqr_constrained = simulate(discrete_lqr_policy, True)

metrics_pdunconstrained = calculate_metrics(pd_unconstrained)
metrics_pdconstrained = calculate_metrics(pd_constrained)

metrics_lqrunconstrained = calculate_metrics(lqr_unconstrained)
metrics_lqrconstrained = calculate_metrics(lqr_constrained)

metrics_dlqrunconstrained = calculate_metrics(dlqr_unconstrained)
metrics_dlqrconstrained = calculate_metrics(dlqr_constrained)

print("PD Unconstrained:", metrics_pdunconstrained)
print("PD Constrained:", metrics_pdconstrained)

print("LQR Unconstrained:", metrics_lqrunconstrained)
print("LQR Constrained:", metrics_lqrconstrained)

print("Discrete LQR Unconstrained:", metrics_dlqrunconstrained)
print("Discrete LQR Constrained:", metrics_dlqrconstrained)

x0 = np.array([INITIAL_POSITION, INITIAL_VELOCITY])

optimal_cost = x0.T @ P @ x0

print("Theoretical optimal cost:", optimal_cost)

print("PD Unconstrained Cost:",
      calculate_lqr_cost(pd_unconstrained, Q, R))

print("PD Constrained Cost:",
      calculate_lqr_cost(pd_constrained, Q, R))

print("LQR Unconstrained Cost:",
      calculate_lqr_cost(lqr_unconstrained, Q, R))

print("LQR Constrained Cost:",
      calculate_lqr_cost(lqr_constrained, Q, R))

print("Discrete LQR Unconstrained Cost:",
      calculate_lqr_cost(dlqr_unconstrained, Q, R))

print("Discrete LQR Constrained Cost:",
      calculate_lqr_cost(dlqr_constrained, Q, R))

J_sim = calculate_lqr_cost(dlqr_unconstrained, Q, R)

J_terminal = calculate_terminal_cost(
    dlqr_unconstrained, Pd
)

J_theoretical = x0.T @ Pd @ x0

J_total = J_sim + J_terminal

print("Simulated cost:", J_sim)
print("Terminal cost:", J_terminal)
print("Total cost:", J_total)
print("Theoretical cost:", J_theoretical)
print("Residual:", J_total - J_theoretical)
