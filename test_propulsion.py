import pygame

from rocket import Rocket
from visualization import Visualizer
from config import *

rocket = Rocket()
visualizer = Visualizer()

running = True

while running:

    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            running = False

        elif event.type == pygame.KEYDOWN:

            if event.key == pygame.K_UP:
                rocket.thrust += 1.0

            elif event.key == pygame.K_DOWN:
                rocket.thrust = max(0.0, rocket.thrust - 1.0)

            elif event.key == pygame.K_SPACE:
                rocket.thrust = 0.0

    visualizer.clock.tick(FPS) / 1000.0
    
    visualizer.draw_environment()
    visualizer.draw_propulsion(rocket)
    visualizer.draw_rocket(rocket)
    visualizer.draw_telemetry(rocket, 0.0)

    pygame.display.flip()

pygame.quit()