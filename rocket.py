import numpy as np
from config import *

class Rocket:

    def __init__(self):
        self.mass = MASS
        self.g = GRAVITY

        self.state = np.array([INITIAL_ALTITUDE, INITIAL_VELOCITY], dtype=float)  # [altitude, velocity]

        self.thrust = 0.0  # Thrust force applied to the rocket

    def dynamics(self, state, thrust):

        z,v = state

        z_dot = v
        v_dot = thrust/ self.mass - self.g

        return np.array([z_dot, v_dot], dtype=float)

    def update(self, thrust, dt):

        self.state += self.dynamics(self.state, thrust) * dt

        self.thrust = thrust

    def reset(self, altitude, velocity):

        self.state = np.array([altitude, velocity], dtype=float)

        self.thrust = 0.0