import pygame
from config import *

class Visualizer:

    def __init__(self):

        pygame.init()

        self.screen = pygame.display.set_mode((SCREEN_WIDTH, SCREEN_HEIGHT))

        pygame.display.set_caption("Project Soft Landing")

        self.clock = pygame.time.Clock()

        self.font = pygame.font.SysFont("monospace", 18)

    def world_to_screen(self, altitude):

        x = SCREEN_WIDTH // 2
        y = GROUND_Y - altitude * SCALE

        return int(x), int(y)

    def draw_environment(self):

        self.screen.fill(SKY_COLOR)

        pygame.draw.rect(self.screen, GROUND_COLOR, (0, GROUND_Y, SCREEN_WIDTH, SCREEN_HEIGHT - GROUND_Y))

        pad_x = (SCREEN_WIDTH - pad_width) // 2

        pygame.draw.rect(
            self.screen,
            PAD_COLOR,
            (pad_x, GROUND_Y, pad_width, pad_height)
        )

    def draw_rocket(self, rocket):

        altitude = rocket.state[0]

        x, y = self.world_to_screen(altitude)

        body_width = 20
        body_height = 40

        pygame.draw.rect(
            self.screen,
            ROCKET_COLOR,
            (x - body_width // 2, y - body_height, body_width, body_height)
        )

        nose_height = 25

        points = [
            (x, y - body_height - nose_height),
            (x - body_width // 2, y - body_height),
            (x + body_width // 2, y - body_height)
        ]

        pygame.draw.polygon(
            self.screen,
            (239, 68, 68),
            points
        )

        fin_width = 12
        fin_height = 20

        left_fin = [
            (x - body_width // 2, y - fin_height),
            (x - body_width // 2 - fin_width, y),
            (x - body_width // 2, y)
        ]

        right_fin = [
            (x + body_width // 2, y - fin_height),
            (x + body_width // 2 + fin_width, y),
            (x + body_width // 2, y)
        ]

        pygame.draw.polygon(
            self.screen,
            (239, 68, 68),
            left_fin
        )

        pygame.draw.polygon(
            self.screen,
            (239, 68, 68),
            right_fin
        )

        window_x = x
        window_y = y - body_height + body_height // 4

        pygame.draw.circle(
            self.screen,
            (96, 165, 250),
            (window_x, window_y),
            5
        )

    def draw_propulsion(self, rocket):

        if rocket.thrust <= 0:
            return

        x, y = self.world_to_screen(rocket.state[0])

        flame_width = 16
        flame_length = min(int(rocket.thrust * 3), 60)

        outer_flame = [
            (x - flame_width // 2, y),
            (x + flame_width // 2, y),
            (x, y + flame_length)
        ]

        inner_flame = [
            (x - int(flame_width / 2 * 0.6), y),
            (x + int(flame_width / 2 * 0.6), y),
            (x, y + int(flame_length * 0.6))
        ]

        pygame.draw.polygon(
            self.screen, (249, 115, 22), outer_flame
        )

        pygame.draw.polygon(
            self.screen, (253, 224, 71), inner_flame
        )

    def draw_telemetry(self, rocket, current_time):

        altitude, velocity = rocket.state

        lines = [
            f"Time:     {current_time:.2f} s",
            f"Altitude: {altitude:.2f} m",
            f"Velocity: {velocity:.2f} m/s",
            f"Thrust:   {rocket.thrust:.2f} N"
        ]

        for i, line in enumerate(lines):

            text = self.font.render(line, True, TEXT_COLOR)

            self.screen.blit(text, (20, 20 + i * 25))

    def draw_mission_status(self, mission, mission_status, impact_velocity):
        
        impact_text = (
        f"{abs(impact_velocity):.2f} m/s"
        if impact_velocity is not None
        else "N/A"
        )
        
        lines = [
            f"Mission:     {mission}",
            f"Mission Status: {mission_status}",
            f"Impact Velocity: {impact_text}"
        ]

        for i, line in enumerate(lines):
        
            text = self.font.render(line, True, TEXT_COLOR)

            self.screen.blit(text, (20, 130 + i * 25))

        



