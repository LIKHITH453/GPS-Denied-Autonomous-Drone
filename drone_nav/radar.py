import math
import pygame
import time
from lidar_reader import RPLidarC1

WIDTH, HEIGHT = 800, 800
CENTER = (WIDTH // 2, HEIGHT // 2)
MIN_DISTANCE = 50
MAX_DISTANCE = 3000
SCALE = (WIDTH // 2) / MAX_DISTANCE

BLACK = (0, 0, 0)
GREEN = (0, 255, 0)
YELLOW = (255, 255, 0)
RED = (255, 0, 0)
DARK_GREEN = (0, 100, 0)
WHITE = (255, 255, 255)


def polar_to_cartesian(angle_deg, distance_mm):
    rad = math.radians(angle_deg)
    r = distance_mm * SCALE
    x = CENTER[0] + int(r * math.cos(rad))
    y = CENTER[1] - int(r * math.sin(rad))
    return x, y


def radar():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("RPLidar C1 Radar")
    clock = pygame.time.Clock()
    font_small = pygame.font.SysFont(None, 20)
    font_title = pygame.font.SysFont(None, 28, bold=True)

    lidar = RPLidarC1()
    lidar.connect("/dev/ttyUSB0", 460800, 3)

    running = True
    points = []
    prev_angle = None

    try:
        for scan in lidar.force_scan():
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

            if MIN_DISTANCE <= scan.distance <= MAX_DISTANCE:
                points.append((scan.angle, scan.distance))

            if prev_angle is not None and scan.angle < prev_angle:
                screen.fill(BLACK)
                for r in range(500, MAX_DISTANCE + 1, 500):
                    pygame.draw.circle(screen, DARK_GREEN, CENTER, int(r * SCALE), 1)
                    label = font_small.render(f"{r // 10} cm", True, WHITE)
                    screen.blit(label, (CENTER[0] + int(r * SCALE) - 25, CENTER[1]))
                for ang, dist in points:
                    px, py = polar_to_cartesian(ang, dist)
                    if dist <= 1000:
                        color = RED
                    elif dist <= 2000:
                        color = YELLOW
                    else:
                        color = GREEN
                    pygame.draw.circle(screen, color, (px, py), 2)
                title = font_title.render("RPLidar C1 Radar", True, WHITE)
                screen.blit(title, (WIDTH // 2 - title.get_width() // 2, HEIGHT - 40))
                pygame.display.flip()
                clock.tick(60)
                points.clear()

            prev_angle = scan.angle
            if not running:
                break
    except KeyboardInterrupt:
        pass
    finally:
        lidar.stop()
        lidar.disconnect()
        pygame.quit()


if __name__ == "__main__":
    radar()
