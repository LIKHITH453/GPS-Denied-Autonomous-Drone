import math
import pygame
import time
import numpy as np
from config import WAYPOINTS, WAYPOINT_RADIUS, GEOFENCE

WIDTH, HEIGHT = 1200, 800
PANEL_W = WIDTH // 2
BAR_H = 80
MAP_H = HEIGHT - BAR_H
LIDAR_SIZE = PANEL_W

CENTER_LIDAR = (PANEL_W // 2, MAP_H // 2)
LIDAR_MIN = 50
LIDAR_MAX = 3000
LIDAR_SCALE = (PANEL_W // 2 - 20) / LIDAR_MAX

MAP_OFFSET_X = PANEL_W
MAP_SIZE = MAP_H
MAP_MARGIN = 30
MAP_AREA = MAP_SIZE - 2 * MAP_MARGIN

BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
GREEN = (0, 255, 0)
RED = (255, 0, 0)
YELLOW = (255, 255, 0)
DARK_GREEN = (0, 100, 0)
DARK_GRAY = (20, 20, 20)
GRAY = (60, 60, 60)
BLUE = (0, 150, 255)
CYAN = (0, 255, 255)
ORANGE = (255, 165, 0)

_state_data = None
_lidar_points = []
_pos_history = []


def polar_to_cartesian(angle_deg, dist_mm):
    rad = math.radians(angle_deg)
    r = dist_mm * LIDAR_SCALE
    x = CENTER_LIDAR[0] + int(r * math.cos(rad))
    y = CENTER_LIDAR[1] - int(r * math.sin(rad))
    return x, y


def draw_lidar(screen, font_small, font_title):
    cx, cy = CENTER_LIDAR
    for r in range(500, LIDAR_MAX + 1, 500):
        pygame.draw.circle(screen, DARK_GREEN, (cx, cy), int(r * LIDAR_SCALE), 1)
        label = font_small.render(f"{r // 10} cm", True, DARK_GREEN)
        screen.blit(label, (cx + int(r * LIDAR_SCALE) + 4, cy - 6))
    for ang, dist in _lidar_points:
        px, py = polar_to_cartesian(ang, dist)
        if dist <= 1000:
            color = RED
        elif dist <= 2000:
            color = YELLOW
        else:
            color = GREEN
        pygame.draw.circle(screen, color, (px, py), 2)
    title = font_title.render("LiDAR Polar Scan", True, GREEN)
    screen.blit(title, (cx - title.get_width() // 2, 8))


def draw_map(screen, font_small, font_title):
    mx = MAP_OFFSET_X + MAP_MARGIN
    my = MAP_MARGIN
    world_size = 100.0
    scale = MAP_AREA / world_size

    pygame.draw.rect(screen, GRAY, (mx, my, MAP_AREA, MAP_AREA), 1)
    for i in range(0, 101, 10):
        px = mx + int(i * scale)
        label_x = font_small.render(str(i), True, DARK_GREEN)
        screen.blit(label_x, (px - 6, my + MAP_AREA + 4))
        label_y = font_small.render(str(i), True, DARK_GREEN)
        screen.blit(label_y, (mx - 22, my + MAP_AREA - int(i * scale) - 6))

    for wp in WAYPOINTS:
        wx = mx + int(wp["x"] * scale)
        wy = my + MAP_AREA - int(wp["y"] * scale)
        pygame.draw.circle(screen, YELLOW, (wx, wy), 5, 1)
        wp_label = font_small.render(f"WP{WAYPOINTS.index(wp) + 1}", True, YELLOW)
        screen.blit(wp_label, (wx + 8, wy - 8))

    if len(_pos_history) > 1:
        pts = []
        for px, py in _pos_history:
            sx = mx + int(px * scale)
            sy = my + MAP_AREA - int(py * scale)
            if mx <= sx <= mx + MAP_AREA:
                pts.append((sx, sy))
        if len(pts) > 1:
            pygame.draw.lines(screen, CYAN, False, pts, 2)

    if _state_data:
        p = _state_data.get("position", {})
        dx = p.get("x", 0)
        dy = p.get("y", 0)
        sx = mx + int(dx * scale)
        sy = my + MAP_AREA - int(dy * scale)
        if mx <= sx <= mx + MAP_AREA:
            pygame.draw.circle(screen, RED, (sx, sy), 6)
            pygame.draw.circle(screen, WHITE, (sx, sy), 6, 1)
        target = _state_data.get("target")
        if target:
            tx = mx + int(target["x"] * scale)
            ty = my + MAP_AREA - int(target["y"] * scale)
            pygame.draw.circle(screen, ORANGE, (tx, ty), 8, 2)

    title = font_title.render("2D Map", True, GREEN)
    screen.blit(title, (mx, my - 22))


def draw_status_bar(screen, font):
    bar_y = MAP_H
    pygame.draw.rect(screen, DARK_GRAY, (0, bar_y, WIDTH, BAR_H))
    pygame.draw.line(screen, GREEN, (0, bar_y), (WIDTH, bar_y), 1)

    if _state_data:
        p = _state_data.get("position", {})
        b = _state_data.get("battery", {})
        target = _state_data.get("target")

        x = p.get("x", 0)
        y = p.get("y", 0)
        z = p.get("z", 0)
        bat_pct = b.get("remaining", 0)
        bat_v = b.get("voltage", 0)

        pos_text = f"X: {x:6.2f}  Y: {y:6.2f}  Z: {z:5.2f}"
        bat_color = GREEN if bat_pct > 50 else YELLOW if bat_pct > 20 else RED
        bat_text = f"BAT: {bat_pct:2d}%  ({bat_v:.1f}V)"

        wp_text = ""
        status = _state_data.get("status") or {}
        mission = status.get("mission") or {}
        wp_text = f"WP: {mission.get('current_index', 0)}/{mission.get('total', 0)}"

        ses = _state_data.get("status") or {}
        sensor_str = ""
        if ses:
            ph = "PIX " + ("✅" if ses.get("pixhawk") else "❌")
            li = "LID " + ("✅" if ses.get("lidar") else "❌")
            uw = "UWB " + ("✅" if ses.get("uwb") else "❌")
            sensor_str = f"{ph}  {li}  {uw}"

        y_offset = bar_y + 8
        surf_pos = font.render(pos_text, True, GREEN)
        screen.blit(surf_pos, (12, y_offset))

        surf_wp = font.render(wp_text, True, YELLOW)
        screen.blit(surf_wp, (350, y_offset))

        surf_bat = font.render(bat_text, True, bat_color)
        screen.blit(surf_bat, (580, y_offset))

        y_offset2 = bar_y + 32
        if sensor_str:
            surf_sen = font.render(sensor_str, True, CYAN)
            screen.blit(surf_sen, (12, y_offset2))

        if target:
            t_text = f"TGT: ({target['x']:.1f}, {target['y']:.1f}, {target['z']:.1f})"
            surf_tgt = font.render(t_text, True, ORANGE)
            screen.blit(surf_tgt, (350, y_offset2))

        if _state_data.get("connected"):
            conn_text = "CONNECTED"
            conn_color = GREEN
        else:
            conn_text = "DISCONNECTED"
            conn_color = RED
        surf_conn = font.render(conn_text, True, conn_color)
        screen.blit(surf_conn, (WIDTH - 150, bar_y + 20))
    else:
        surf = font.render("Waiting for data...", True, YELLOW)
        screen.blit(surf, (12, bar_y + 20))


def run_display(state_data, lidar_point_queue=None):
    global _state_data, _lidar_points, _pos_history
    _state_data = state_data
    _pos_history.clear()

    pygame.init()
    screen = pygame.display.set_mode((WIDTH, HEIGHT))
    pygame.display.set_caption("GDN Drone Display")
    clock = pygame.time.Clock()
    font_small = pygame.font.SysFont("monospace", 16)
    font_title = pygame.font.SysFont("monospace", 20, bold=True)
    font_bar = pygame.font.SysFont("monospace", 18)

    running = True
    while running:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False

        if lidar_point_queue is not None:
            try:
                while True:
                    ang, dist = lidar_point_queue.get_nowait()
                    if LIDAR_MIN <= dist <= LIDAR_MAX:
                        _lidar_points.append((ang, dist))
            except Exception:
                pass
            if len(_lidar_points) > 2000:
                _lidar_points = _lidar_points[-1000:]

        p = _state_data.get("position", {})
        _pos_history.append((p.get("x", 0), p.get("y", 0)))
        if len(_pos_history) > 500:
            _pos_history = _pos_history[-500:]

        screen.fill(BLACK)

        pygame.draw.line(screen, GREEN, (PANEL_W, 0), (PANEL_W, MAP_H), 1)
        pygame.draw.line(screen, GREEN, (0, MAP_H), (WIDTH, MAP_H), 1)

        draw_lidar(screen, font_small, font_title)
        draw_map(screen, font_small, font_title)
        draw_status_bar(screen, font_bar)

        pygame.display.flip()
        clock.tick(30)

    pygame.quit()
