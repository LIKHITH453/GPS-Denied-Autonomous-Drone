import math
import pygame
import time
from pyrplidar import PyRPlidar

WIDTH, HEIGHT = 800, 800
CENTER = (WIDTH // 2, HEIGHT // 2)
MIN_DIST = 50
MAX_DIST = 8000
SCALE = (WIDTH // 2 - 20) / MAX_DIST

BLACK = (0, 0, 0)
GREEN = (0, 255, 0)
YELLOW = (255, 255, 0)
RED = (255, 0, 0)
DARK_GREEN = (0, 100, 0)
WHITE = (255, 255, 255)
CYAN = (0, 255, 255)


def polar_to_cartesian(angle_deg, dist_mm):
    rad = math.radians(angle_deg)
    r = dist_mm * SCALE
    x = CENTER[0] + int(r * math.cos(rad))
    y = CENTER[1] - int(r * math.sin(rad))
    return x, y


def main():
    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("RPLidar C1 - Live Scan")
    clock = pygame.time.Clock()
    font_small = pygame.font.SysFont(None, 18)
    font_title = pygame.font.SysFont(None, 26, bold=True)

    lidar = PyRPlidar()
    lidar.connect(port="/dev/ttyUSB0", baudrate=460800, timeout=3)
    lidar.set_motor_pwm(660)
    time.sleep(2)

    scan_generator = lidar.start_scan()

    points = []
    sweep_count = 0
    prev_angle = None
    running = True

    try:
        for scan in scan_generator():
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False

            if MIN_DIST <= scan.distance <= MAX_DIST:
                points.append((scan.angle, scan.distance))

            if prev_angle is not None and scan.angle < prev_angle:
                sweep_count += 1
                screen.fill(BLACK)

                for r in range(1000, MAX_DIST + 1, 1000):
                    pygame.draw.circle(screen, DARK_GREEN, CENTER, int(r * SCALE), 1)
                    d = f"{r // 1000}.{r // 100 % 10}m"
                    lbl = font_small.render(d, True, DARK_GREEN)
                    screen.blit(lbl, (CENTER[0] + int(r * SCALE) + 4, CENTER[1]))

                for ang, dist in points:
                    px, py = polar_to_cartesian(ang, dist)
                    if dist <= 1000:
                        c = RED
                    elif dist <= 3000:
                        c = YELLOW
                    elif dist <= 5000:
                        c = CYAN
                    else:
                        c = GREEN
                    pygame.draw.circle(screen, c, (px, py), 2)

                info = font_title.render(
                    f"RPLidar C1  |  Sweeps: {sweep_count}  |  Points: {len(points)}",
                    True,
                    WHITE,
                )
                screen.blit(info, (WIDTH // 2 - info.get_width() // 2, HEIGHT - 40))

                pygame.display.flip()
                clock.tick(60)
                points.clear()

            prev_angle = scan.angle
            if not running:
                break

        print(f"Stopped after {sweep_count} sweeps")
    except KeyboardInterrupt:
        print("\nInterrupted")
    finally:
        lidar.stop()
        lidar.set_motor_pwm(0)
        lidar.disconnect()
        pygame.quit()


if __name__ == "__main__":
    main()
