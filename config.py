# Simulation parameters

DT = 0.01
GRAVITY = 9.81

# Rocket parameters

MASS = 1.0

# Initial conditions

INITIAL_ALTITUDE = 0.0
INITIAL_VELOCITY = 0.0

# Landing coordinates

TARGET_ALTITUDE = 0.0
TARGET_VELOCITY = 0.0

# Visualization parameters
SCREEN_WIDTH = 600
SCREEN_HEIGHT = 800

FPS = 60
SCALE = 6.0  # pixels per metre

GROUND_Y = 720

pad_width = 120
pad_height = 8

# Actuator limits
MIN_THRUST = 0.0
MAX_THRUST = 25.0

# PD controller gains
KP = 4.0
KD = 10.0

LANDING_TOLERANCE = 0.01  # metres

U_MIN = MIN_THRUST - MASS * GRAVITY
U_MAX = MAX_THRUST - MASS * GRAVITY

N = 50

# Colors
SKY_COLOR = (15, 23, 42)
GROUND_COLOR = (51, 65, 85)
ROCKET_COLOR = (226, 232, 240)
PAD_COLOR = (148, 163, 184)
TEXT_COLOR = (255, 255, 255)
STATUS_COLORS = {
            "READY": (148, 163, 184),
            "IN FLIGHT": (96, 165, 250),
            "Soft Landing": (34, 197, 94),
            "Hard Landing": (234, 179, 8),
            "Crashed": (239, 68, 68)
        }


SOFT_LANDING_SPEED = 1.0
HARD_LANDING_SPEED = 3.0