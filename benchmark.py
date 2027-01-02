import numpy as np
import matplotlib.pyplot as plt
import time

from rocket import Rocket
from config import *
from controller import (
    pd_controller,
    lqr_controller,
    mpc
)

def simulate_landing(controller, initial_altitude, initial_velocity, max_time = 60.0):

    rocket = Rocket()

    rocket.reset(initial_altitude, initial_velocity)

    target_state = np.array([0.0, 0.0])

    DT = 0.01

    current_time = 0.0
    impact_velocity = None
    mission_status = "IN FLIGHT"
    mission = "LANDING"

    time_history = []
    altitude_history = []
    velocity_history = []
    thrust_history = []
    computation_time_history = []

    while current_time < max_time:

        start = time.perf_counter()

        try:
            thrust = controller(rocket.state, target_state)

        except RuntimeError as error:
            mission_status = "Controller Failure"
            print(f"Controller failed: {error}")
            break

        end = time.perf_counter()

        computation_time_history.append(end - start)

        time_history.append(current_time)
        altitude_history.append(rocket.state[0])
        velocity_history.append(rocket.state[1])
        thrust_history.append(thrust)

        rocket.update(thrust, DT)

        current_time += DT

        if (rocket.state[0] <= 0.0 or (mission == "LANDING" and rocket.state[0] <= LANDING_TOLERANCE and rocket.state[1] <= 0.0)):
        
            # Landing assessment
            if mission == "LANDING" and impact_velocity is None:

                impact_velocity = rocket.state[1]

                if abs(impact_velocity) <= SOFT_LANDING_SPEED:
                    mission_status = "Soft Landing"

                elif abs(impact_velocity) <= HARD_LANDING_SPEED:
                    mission_status = "Hard Landing"

                else:
                    mission_status = "Crashed"

                thrust = 0.0
                rocket.thrust = 0.0

                print(mission_status, impact_velocity)
                print(f"Controller: {controller.__name__}")
                print(f"Landing duration: {current_time:.2f} s")
                print(f"Impact speed: {abs(impact_velocity):.6f} m/s")

                break

    if mission_status == "IN FLIGHT":
        mission_status = "Timeout"

    return {
        "controller": controller.__name__,
        "time": np.array(time_history),
        "altitude": np.array(altitude_history),
        "velocity": np.array(velocity_history),
        "thrust": np.array(thrust_history),
        "computation_time": np.array(computation_time_history),
        "landing_duration": current_time,
        "impact_velocity": impact_velocity,
        "status": mission_status
    }

def calculate_metrics(results):

    thrust = results["thrust"]
    velocity = results["velocity"]
    computation_time = results["computation_time"]

    max_descent_speed = max(0.0, -np.min(velocity))

    total_impulse = np.sum(thrust) * DT

    control_effort = np.sum((thrust - MASS * GRAVITY)**2) * DT

    saturated = (
    np.isclose(thrust, MIN_THRUST) |
    np.isclose(thrust, MAX_THRUST))

    saturation_percentage = np.mean(saturated) * 100

    mean_compute_time = np.mean(computation_time) * 1000

    max_compute_time = np.max(computation_time) * 1000

    deadline_miss_percentage = np.mean(computation_time > DT) * 100

    cold_start_time = computation_time[0] * 1000

    steady_compute_time = computation_time[1:]

    steady_mean = np.mean(steady_compute_time) * 1000

    steady_max = np.max(steady_compute_time) * 1000

    steady_deadline_miss = np.mean(
        steady_compute_time > DT
    ) * 100

    return {
    "Max Descent Speed": max_descent_speed,
    "Total Impulse": total_impulse,
    "Control Effort": control_effort,
    "Saturation %": saturation_percentage,
    "Mean Compute Time (ms)": mean_compute_time,
    "Max Compute Time (ms)": max_compute_time,
    "Deadline Miss %": deadline_miss_percentage,
    "Cold Start Time (ms)": cold_start_time,
    "Steady Mean Compute Time (ms)": steady_mean,
    "Steady Max Compute Time (ms)": steady_max,
    "Steady Deadline Miss %": steady_deadline_miss
}

def plot_results(all_results):

    fig, axes = plt.subplots(
        3, 1,
        figsize=(12, 10),
        sharex=True
    )

    for results in all_results:

        t = results["time"]
        label = results["controller"]

        axes[0].plot(t, results["altitude"], label=label)
        axes[1].plot(t, results["velocity"], label=label)
        axes[2].plot(t, results["thrust"], label=label)

    axes[2].axhline(
        MASS * GRAVITY,
        linestyle="--",
        label="Hover thrust"
    )

    axes[2].axhline(
        MAX_THRUST,
        linestyle=":",
        label="Maximum thrust"
    )

    axes[2].axhline(
        MIN_THRUST,
        linestyle=":",
        label="Minimum thrust"
    )

    axes[0].set_ylabel("Altitude (m)")
    axes[1].set_ylabel("Velocity (m/s)")
    axes[2].set_ylabel("Thrust (N)")
    axes[2].set_xlabel("Time (s)")

    for ax in axes:
        ax.grid(True)
        ax.legend()

    fig.suptitle("Project Soft Landing: Controller Comparison")

    plt.tight_layout()
    plt.savefig("controller_comparison.png", dpi=300)
    plt.show()

def run_benchmark():

    initial_conditions = [
    (20.0, -20.0),
    (18.0, -20.0),
    (16.0, -20.0),
    (15.0, -20.0),
    (14.0, -20.0),
    (13.5, -20.0),
    (13.0, -20.0),
    (12.0, -20.0)
]

    controllers = [
        pd_controller,
        lqr_controller,
        mpc
    ]

    all_experiments = []

    for altitude, velocity in initial_conditions:

        for controller in controllers:

            results = simulate_landing(
                controller,
                altitude,
                velocity
            )

            results["initial_altitude"] = altitude
            results["initial_velocity"] = velocity

            all_experiments.append(results)

    return all_experiments

if __name__ == "__main__":

    all_experiments = run_benchmark()