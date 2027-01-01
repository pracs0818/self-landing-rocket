import numpy as np
import matplotlib.pyplot as plt

from rocket import Rocket
from config import *

rocket = Rocket()

simulation_time = 4.0
num_steps = int(simulation_time / DT)

time_history = [0.0]

state_history = [rocket.state.copy()]

for k in range(num_steps):

    thrust = 0.0 

    rocket.update(thrust, DT)

    current_time = (k + 1) * DT

    time_history.append(current_time)
    state_history.append(rocket.state.copy())

time_history = np.array(time_history)
state_history = np.array(state_history)

z_analytical = (
    INITIAL_ALTITUDE
    + INITIAL_VELOCITY * time_history
    - 0.5 * GRAVITY * time_history**2
)

v_analytical = (
    INITIAL_VELOCITY
    - GRAVITY * time_history
)

fig, ax = plt.subplots(2, 1, figsize=(10, 8))

ax[0].plot(time_history, state_history[:, 0], label="Numerical Altitude", color="blue")
ax[0].plot(time_history, z_analytical, label="Analytical Altitude", color="orange", linestyle="--")
ax[0].set_xlabel("Time (s)")
ax[0].set_ylabel("Altitude (m)")
ax[0].set_title("Rocket Altitude vs Time")
ax[0].legend()

ax[1].plot(time_history, state_history[:, 1], label="Numerical Velocity", color="green")
ax[1].plot(time_history, v_analytical, label="Analytical Velocity", color="red", linestyle="--")
ax[1].set_xlabel("Time (s)")
ax[1].set_ylabel("Velocity (m/s)")
ax[1].set_title("Rocket Velocity vs Time")
ax[1].legend()      

plt.tight_layout()
plt.show()