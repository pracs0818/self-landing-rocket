import pygame

from rocket import Rocket
from visualization import Visualizer
from config import *

import numpy as np
from controller import pd_controller, lqr_controller, mpc_controller

rocket = Rocket()
visualizer = Visualizer()

running = True

current_time = 0.0
accumulator = 0.0
thrust = 0.0

mission = "SANDBOX"
mission_status = "READY"
impact_velocity = None

control_mode = "MANUAL"

target_state = np.array([
    TARGET_ALTITUDE,
    TARGET_VELOCITY
])


def reset_mission(rocket, mission):

    if mission == "SANDBOX":
        rocket.reset(0.0, 0.0)

    elif mission == "LANDING":
        rocket.reset(80.0, 0.0)


while running:

    # Keyboard controls
    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            running = False

        elif event.type == pygame.KEYDOWN:

            if event.key == pygame.K_UP:
                if impact_velocity is None and control_mode == "MANUAL":
                    thrust = min(MAX_THRUST, thrust + 1.0)

            elif event.key == pygame.K_DOWN:
                if impact_velocity is None and control_mode == "MANUAL":
                    thrust = max(0.0, thrust - 1.0)

            elif event.key == pygame.K_SPACE:
                if impact_velocity is None and control_mode == "MANUAL":
                    thrust = 0.0

            elif event.key == pygame.K_p:
                control_mode = "PD"

            elif event.key == pygame.K_l:
                control_mode = "LQR"

            elif event.key == pygame.K_c:
                control_mode = "MPC"

            elif event.key == pygame.K_m:
                control_mode = "MANUAL"

            elif event.key in (pygame.K_1, pygame.K_2, pygame.K_r):

                if event.key == pygame.K_1:
                    mission = "SANDBOX"

                elif event.key == pygame.K_2:
                    mission = "LANDING"

                reset_mission(rocket, mission)

                thrust = 0.0
                current_time = 0.0
                accumulator = 0.0
                impact_velocity = None

                mission_status = (
                    "IN FLIGHT" if mission == "LANDING"
                    else "READY"
                )

    # Frame timing
    frame_time = visualizer.clock.tick(FPS) / 1000.0
    accumulator += frame_time

    # Physics loop
    while accumulator >= DT:

        # Freeze completed landing missions
        if mission == "LANDING" and impact_velocity is not None:
            accumulator = 0.0
            break

        if control_mode == "PD":
            thrust = pd_controller(rocket.state, target_state)

        if control_mode == "LQR":
            thrust = lqr_controller(rocket.state, target_state)

        if control_mode == "MPC":
            thrust = mpc_controller(rocket.state)

        rocket.update(thrust, DT)

        current_time += DT
        accumulator -= DT

        # Ground contact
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
                print(f"Controller: {control_mode}")
                print(f"Landing duration: {current_time:.2f} s")
                print(f"Impact speed: {abs(impact_velocity):.6f} m/s")

            # Clamp altitude and velocity
            rocket.state[0] = 0.0
            rocket.state[1] = max(0.0, rocket.state[1])

        # Update sandbox status
        if mission == "SANDBOX":

            if rocket.state[0] > 0.0:
                mission_status = "IN FLIGHT"

            else:
                mission_status = "READY"

    # Rendering
    visualizer.draw_environment()
    visualizer.draw_propulsion(rocket)
    visualizer.draw_rocket(rocket)
    visualizer.draw_telemetry(rocket, current_time)
    visualizer.draw_mission_status(mission, mission_status, impact_velocity)

    mode_text = visualizer.font.render(
    f"Controller: {control_mode}",
    True,
    TEXT_COLOR
)

    visualizer.screen.blit(mode_text, (20, 205))

    pygame.display.flip()

pygame.quit()