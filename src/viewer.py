"""Pygame drawing for the simulation viewer: the map, the side panel and event effects."""

import math
import sys

import pygame
import pygame.gfxdraw as gfx

from allocation import assign_waiting_tasks
from astar import astar
from navigation import plan_actions, route_blocked

BACKGROUND, PANEL, CARD, EDGE = (12, 16, 24), (19, 25, 36), (27, 35, 50), (40, 51, 70)
FLOOR, FLOOR_ALT, GRID_LINE, FRAME = (24, 31, 44), (27, 34, 48), (36, 45, 62), (48, 60, 80)
WALL, WALL_TOP = (64, 77, 100), (92, 108, 136)
OBSTACLE, OBSTACLE_DARK, HIT = (245, 120, 40), (170, 70, 18), (240, 64, 64)
TEXT, MUTED, FAINT, WHITE = (236, 241, 248), (138, 152, 174), (92, 106, 128), (255, 255, 255)
GOOD, WARNING, ACCENT = (80, 206, 140), (246, 190, 80), (102, 178, 255)

# One colour per robot; tasks use green / yellow / red, so these avoid them
ROBOT_COLORS = [(72, 140, 255), (168, 110, 255), (32, 200, 196), (255, 96, 170), (110, 116, 255),
                (60, 186, 250), (214, 150, 96), (150, 166, 196), (224, 104, 240), (90, 150, 210)]
PRIORITY_COLORS = {1: (64, 196, 128), 2: (242, 190, 48), 3: (240, 74, 66)}
STATUS_COLORS = {"Moving": (72, 140, 255), "Dodging": (32, 200, 196), "Waiting": (242, 176, 48),
                 "Blocked": (240, 120, 64), "Idle": FAINT}

MOVE_MS = 240      # how long one move takes on screen
EVENT_MS = 1300    # how long event effects last
DETAIL = 4         # sprites are drawn this many times larger, then scaled down smoothly


def robot_color(i):
    return ROBOT_COLORS[i % len(ROBOT_COLORS)]


def shade(color, factor):
    """Darker (factor < 1) or lighter (factor > 1) version of a colour."""
    if factor < 1:
        return tuple(int(c * factor) for c in color)
    return tuple(int(c + (255 - c) * (factor - 1)) for c in color)


def use_real_pixels():
    """Draw sharply under Windows display scaling instead of being stretched."""
    if sys.platform == "win32":
        import ctypes
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except (AttributeError, OSError):
            pass


def arrow(surface, color, center, direction, length, width):
    """Small triangle at `center` pointing along `direction` (d_row, d_col)."""
    (x, y), (d_row, d_col) = center, direction
    side = (-d_row * width, d_col * width)
    pygame.draw.polygon(surface, color, [
        (x + d_col * length, y + d_row * length),
        (x + side[0], y + side[1]), (x - side[0], y - side[1])])


def paint_robot(surface, s, color, heading):
    c, r = s / 2, s * 0.38
    pygame.draw.circle(surface, shade(color, 0.4), (c, c + s * 0.05), r)
    pygame.draw.circle(surface, shade(color, 0.72), (c, c), r)
    pygame.draw.circle(surface, color, (c, c - r * 0.06), r * 0.86)
    pygame.draw.circle(surface, shade(color, 1.4), (c - r * 0.3, c - r * 0.36), r * 0.26)
    arrow(surface, WHITE, (c + heading[1] * r * 0.95, c + heading[0] * r * 0.95), heading, r * 0.3, r * 0.26)


def paint_task(surface, s, color, ring):
    box = pygame.Rect(0, 0, s * 0.56, s * 0.56)
    box.center = (s / 2, s / 2)
    radius = int(s * 0.1)
    if ring:
        pygame.draw.rect(surface, ring, box.inflate(s * 0.26, s * 0.26), int(s * 0.06), border_radius=int(s * 0.18))
    pygame.draw.rect(surface, shade(color, 0.5), box.move(0, s * 0.05), border_radius=radius)
    pygame.draw.rect(surface, color, box, border_radius=radius)
    pygame.draw.rect(surface, shade(color, 0.8), (box.centerx - box.w * 0.1, box.y, box.w * 0.2, box.h))
    pygame.draw.rect(surface, shade(color, 1.28), (box.x, box.y, box.w, box.h * 0.27),
                     border_top_left_radius=radius, border_top_right_radius=radius)


def paint_obstacle(surface, s, direction):
    c, r = s / 2, s * 0.33
    pygame.draw.circle(surface, OBSTACLE_DARK, (c, c + s * 0.04), r)
    pygame.draw.circle(surface, OBSTACLE, (c, c), r)
    pygame.draw.circle(surface, OBSTACLE_DARK, (c, c), r * 0.72, int(s * 0.045))
    arrow(surface, (255, 240, 226), (c - direction[1] * r * 0.3, c - direction[0] * r * 0.3),
          direction, r * 0.85, r * 0.42)


def paint_hazard(surface, s):
    surface.fill((*OBSTACLE, 34))
    for k in range(-s, s, s // 4):
        pygame.draw.line(surface, (*OBSTACLE, 120), (k, s), (k + s, 0), int(s * 0.07))
    pygame.draw.rect(surface, (*OBSTACLE, 190), surface.get_rect(), int(s * 0.03))


def dashed_path(surface, color, points, width, dash, phase):
    """Dashes along a polyline; `phase` slides them along so they march."""
    travelled = -phase % (dash * 2)
    for (x1, y1), (x2, y2) in zip(points, points[1:]):
        length = math.hypot(x2 - x1, y2 - y1)
        if length == 0:
            continue
        ux, uy = (x2 - x1) / length, (y2 - y1) / length
        pos = 0.0
        while pos < length:
            offset = travelled % (dash * 2)
            step = min((dash if offset < dash else dash * 2) - offset, length - pos)
            if offset < dash:
                pygame.draw.line(surface, color, (x1 + ux * pos, y1 + uy * pos),
                                 (x1 + ux * (pos + step), y1 + uy * (pos + step)), width)
            pos += step
            travelled += step


class Viewer:
    """One world on screen: runs turns, remembers what happened and draws it."""

    def __init__(self, env, seed, screen_size, show_paths=True, show_danger=True, net=None):
        self.env, self.seed = env, seed
        self.net = net    # trained Q-network, or None for the rule-based robots
        self.show_paths, self.show_danger = show_paths, show_danger

        # Sizes follow the screen so the window is as large as it can be
        usable_w, usable_h = int(screen_size[0] * 0.94), int(screen_size[1] * 0.86)
        self.scale = max(1.0, usable_h / 760)
        px = self.px
        self.margin, panel_width = px(22), px(400)
        room = min(usable_h - 2 * self.margin, usable_w - panel_width - 3 * self.margin)
        self.cell = max(12, min(room // env.grid_size, px(64)))
        self.grid_px = self.cell * env.grid_size
        self.size = (self.grid_px + panel_width + 3 * self.margin,
                     max(self.grid_px + 2 * self.margin, min(usable_h, px(760))))
        self.origin = (self.margin, (self.size[1] - self.grid_px) // 2)
        self.panel = pygame.Rect(self.grid_px + 2 * self.margin + px(10), 0, panel_width - px(10), self.size[1])

        def font(size, bold=False):
            return pygame.font.SysFont("segoeuisemibold" if bold else "segoeui", px(size), bold=False)
        self.fonts = {"title": font(21, True), "big": font(24, True), "label": font(11, True),
                      "small": font(11), "tag": font(13, True),
                      "map": font(max(9, min(17, self.cell / self.scale * 0.42)), True)}

        self.sprites = {}
        self.floor = self.make_floor()
        self.prev_robots = list(env.robots)
        self.prev_obstacles = [position for position, _ in env.moving_obstacles]
        self.heading = [(0, 1)] * len(env.robots)
        self.status = ["Idle"] * len(env.robots)
        self.events = []                   # (start ms, label, cell, colour)
        self.history = [0]                 # deliveries so far, one entry per turn
        self.last_step = -10 ** 9          # ms; the first frame shows no animation
        self.plan()

    def px(self, value):
        return round(value * self.scale)

    # ---------- simulation ----------

    def plan(self):
        """Each robot's current route and next turn's obstacle cells, for drawing."""
        env = self.env
        self.paths = []
        for i, task in enumerate(env.assignments):
            path = task and (astar(env.robots[i], task, route_blocked(env, i), env.grid_size)
                             or astar(env.robots[i], task, env.walls, env.grid_size))
            self.paths.append(path)
        self.danger = env.obstacle_forecast(1)[0]

    def step(self, now):
        """Run one simulation turn and record what happened."""
        env = self.env
        before_tasks = list(env.assignments)
        assign_waiting_tasks(env)
        for i, (old, new) in enumerate(zip(before_tasks, env.assignments)):
            if old is not None and new != old:
                label, color = (("gave up", WARNING) if new is None else
                                ("swap", robot_color(i)) if new in before_tasks else
                                ("urgent", PRIORITY_COLORS[env.priority_of(new)]))
                self.events.append((now, label, env.robots[i], color))

        forecast = env.obstacle_forecast(2)
        if self.net is None:
            actions = plan_actions(env, env.assignments)
        else:
            from rl import choose   # imported here so the rule-based viewer does not need torch
            actions = choose(env, self.net)[0]
        before = list(env.robots)
        open_tasks = {task: env.priority_of(task) for task in env.tasks}
        self.prev_robots = before
        self.prev_obstacles = [position for position, _ in env.moving_obstacles]
        self.last_step = now

        env.step(actions)

        obstacle_cells = {position for position, _ in env.moving_obstacles}
        self.events += [(now, "hit!", cell, HIT) for cell in before if cell in obstacle_cells]
        self.events += [(now, "+1", task, PRIORITY_COLORS[priority])
                        for task, priority in open_tasks.items() if task not in env.tasks]
        for i, action in enumerate(actions):
            moved = env.robots[i] != before[i]
            if moved:
                self.heading[i] = (env.robots[i][0] - before[i][0], env.robots[i][1] - before[i][1])
            self.status[i] = ("Blocked" if action != 4 and not moved else
                              "Dodging" if moved and before[i] in forecast[1] else
                              "Moving" if moved else
                              "Idle" if env.assignments[i] is None else "Waiting")
        self.history.append(env.completed)
        self.plan()

    # ---------- cached images ----------

    def sprite(self, key, paint, *args):
        """Image of one cell, painted once at high resolution and reused."""
        if key not in self.sprites:
            big = pygame.Surface((self.cell * DETAIL, self.cell * DETAIL), pygame.SRCALPHA)
            paint(big, self.cell * DETAIL, *args)
            self.sprites[key] = pygame.transform.smoothscale(big, (self.cell, self.cell))
        return self.sprites[key]

    def glow(self, color, strength):
        key = ("glow", color, strength)
        if key not in self.sprites:
            size = int(self.cell * 1.9)
            surface = pygame.Surface((size, size), pygame.SRCALPHA)
            for k in range(16, 0, -1):
                alpha = int(strength * (1 - k / 16) ** 1.6)
                pygame.draw.circle(surface, (*color, alpha), (size / 2, size / 2), size / 2 * k / 16)
            self.sprites[key] = surface
        return self.sprites[key]

    def make_floor(self):
        """Floor, grid lines and walls never change, so they are drawn once."""
        env, cell, size = self.env, self.cell * 2, self.grid_px * 2
        surface = pygame.Surface((size, size))
        surface.fill(FLOOR)
        for row in range(env.grid_size):
            for col in range(row % 2 ^ 1, env.grid_size, 2):
                surface.fill(FLOOR_ALT, (col * cell, row * cell, cell, cell))
        for k in range(env.grid_size + 1):
            pygame.draw.line(surface, GRID_LINE, (k * cell, 0), (k * cell, size), 2)
            pygame.draw.line(surface, GRID_LINE, (0, k * cell), (size, k * cell), 2)
        shadow = pygame.Surface((size, size), pygame.SRCALPHA)
        for row, col in env.walls:
            pygame.draw.rect(shadow, (0, 0, 0, 95), (col * cell + cell // 9, row * cell + cell // 9, cell, cell),
                             border_radius=cell // 8)
        surface.blit(shadow, (0, 0))
        for row, col in env.walls:
            base = pygame.Rect(col * cell, row * cell, cell, cell).inflate(-cell // 12, -cell // 12)
            pygame.draw.rect(surface, WALL, base, border_radius=cell // 8)
            pygame.draw.rect(surface, WALL_TOP, base.inflate(-cell // 6, -cell // 6).move(0, -cell // 16),
                             border_radius=cell // 10)
        return pygame.transform.smoothscale(surface, (self.grid_px, self.grid_px))

    # ---------- drawing ----------

    def text(self, screen, font, value, position, color=TEXT, anchor="topleft"):
        image = self.fonts[font].render(str(value), True, color)
        rect = image.get_rect(**{anchor: position})
        screen.blit(image, rect)
        return rect

    def draw(self, screen, now, paused, speed):
        screen.fill(BACKGROUND)
        self.draw_map(screen, now)
        self.draw_panel(screen, paused, speed)

    def draw_map(self, screen, now):
        env, cell, (ox, oy) = self.env, self.cell, self.origin
        board = pygame.Rect(ox, oy, self.grid_px, self.grid_px)
        pygame.draw.rect(screen, FRAME, board.inflate(self.px(8), self.px(8)), border_radius=self.px(8))
        screen.blit(self.floor, board)
        t = 1 - (1 - min(1.0, (now - self.last_step) / MOVE_MS)) ** 3      # ease-out

        def center(c):
            return (ox + c[1] * cell + cell / 2, oy + c[0] * cell + cell / 2)

        def between(a, b):
            (x1, y1), (x2, y2) = center(a), center(b)
            return (x1 + (x2 - x1) * t, y1 + (y2 - y1) * t)

        def stamp(image, point):
            screen.blit(image, image.get_rect(center=(round(point[0]), round(point[1]))))

        if self.show_danger:
            for row, col in self.danger:
                screen.blit(self.sprite("hazard", paint_hazard), (ox + col * cell, oy + row * cell))

        robots = [between(self.prev_robots[i], c) for i, c in enumerate(env.robots)]
        if self.show_paths:
            for i, path in enumerate(self.paths):
                if path and len(path) > 1:
                    dashed_path(screen, shade(robot_color(i), 0.85), [robots[i]] + [center(c) for c in path[1:]],
                                max(2, cell // 12), max(4, cell // 5), now / 30)

        owner = {task: i for i, task in enumerate(env.assignments) if task is not None}
        pulse = int(6 + 7 * (0.5 + 0.5 * math.sin(now / 260))) * 10          # urgent tasks pulse
        for task in env.tasks:
            if env.priority_of(task) >= 3:
                stamp(self.glow(PRIORITY_COLORS[3], pulse), center(task))
        for i, point in enumerate(robots):
            stamp(self.glow(robot_color(i), 70), point)

        for task in env.tasks:
            priority = env.priority_of(task)
            ring = robot_color(owner[task]) if task in owner else None
            stamp(self.sprite(("task", priority, ring), paint_task, PRIORITY_COLORS[priority], ring), center(task))
            if cell >= 22:
                x, y = center(task)
                self.text(screen, "map", priority, (x, y + cell * 0.04), WHITE, "center")
        for index, (position, direction) in enumerate(env.moving_obstacles):
            stamp(self.sprite(("obstacle", direction), paint_obstacle, direction),
                  between(self.prev_obstacles[index], position))
        for i, point in enumerate(robots):
            stamp(self.sprite(("robot", i % len(ROBOT_COLORS), self.heading[i]), paint_robot,
                              robot_color(i), self.heading[i]), point)
            if cell >= 18:
                self.text(screen, "map", i, (point[0], point[1] - cell * 0.03), WHITE, "center")

        self.events = [e for e in self.events if now - e[0] < EVENT_MS]
        placed = []
        for start, label, where, color in self.events:
            age = (now - start) / EVENT_MS
            x, y = center(where)
            if label in ("+1", "hit!"):                      # expanding ring
                for k in range(max(2, cell // 14)):
                    gfx.aacircle(screen, int(x), int(y), int(cell * (0.4 + 0.9 * age)) - k,
                                 (*color, int(255 * (1 - age) ** 1.5)))
            image = self.fonts["tag"].render(label, True, WHITE)
            box = image.get_rect(center=(x, y - cell * (0.75 + 0.5 * age))).inflate(self.px(14), self.px(6))
            while box.collidelist(placed) != -1:             # stack labels instead of overlapping
                box.move_ip(0, -box.height - 2)
            box.clamp_ip(board)
            placed.append(box)
            tag = pygame.Surface(box.size, pygame.SRCALPHA)
            fade = int(255 * min(1.0, 2.5 * (1 - age)))
            pygame.draw.rect(tag, (*shade(color, 0.75), int(fade * 0.92)), tag.get_rect(), border_radius=box.height // 2)
            image.set_alpha(fade)
            tag.blit(image, image.get_rect(center=tag.get_rect().center))
            screen.blit(tag, box)

    def card(self, screen, rect):
        pygame.draw.rect(screen, CARD, rect, border_radius=self.px(10))
        pygame.draw.rect(screen, EDGE, rect, 1, border_radius=self.px(10))
        return rect

    def draw_panel(self, screen, paused, speed):
        env, px, text = self.env, self.px, self.text
        left, right, width = self.panel.x, self.panel.right, self.panel.width
        pygame.draw.rect(screen, PANEL, (left - px(20), 0, width + px(20) + self.margin, self.size[1]))
        metrics = env.metrics()
        gap = px(8)

        y = px(20)
        text(screen, "title", "Robot Coordination", (left, y))
        state, color = ("PAUSED", WARNING) if paused else ("LIVE", GOOD)
        pill = pygame.Rect(right - px(70), y + px(3), px(70), px(22))
        pygame.draw.rect(screen, shade(color, 0.3), pill, border_radius=pill.height // 2)
        pygame.draw.circle(screen, color, (pill.x + px(12), pill.centery), px(4))
        text(screen, "label", state, (pill.x + px(21), pill.centery), color, "midleft")
        text(screen, "small", f"Seed {self.seed}  ·  {env.grid_size}×{env.grid_size} grid  ·  turn {env.turn}"
             f"  ·  {speed:g} turns/s" + ("  ·  RL" if self.net else ""), (left, y + px(32)), MUTED)
        y += px(62)

        avg = metrics["avg_completion_time"]
        tiles = [("DELIVERED", env.completed, GOOD), ("OPEN TASKS", len(env.tasks), WARNING),
                 ("AVG. TIME", "–" if avg is None else f"{avg:.1f}", ACCENT),
                 ("HITS", env.obstacle_hits, HIT if env.obstacle_hits else FAINT)]
        tile_w = (width - 3 * gap) // 4
        for k, (label, value, accent) in enumerate(tiles):
            rect = self.card(screen, pygame.Rect(left + k * (tile_w + gap), y, tile_w, px(62)))
            pygame.draw.rect(screen, accent, (rect.x, rect.y + px(10), px(3), rect.height - px(20)), border_radius=px(2))
            text(screen, "big", value, (rect.x + px(12), rect.y + px(6)))
            text(screen, "label", label, (rect.x + px(12), rect.bottom - px(8)), MUTED, "bottomleft")
        y += px(72)

        # Completion bar and deliveries-over-time chart
        rate = metrics["completion_rate"] or 0
        inner = self.card(screen, pygame.Rect(left, y, width, px(96))).inflate(-px(28), -px(22))
        text(screen, "label", "COMPLETION", inner.topleft, MUTED)
        text(screen, "label", f"{rate * 100:.0f}%", inner.topright, TEXT, "topright")
        bar = pygame.Rect(inner.x, inner.y + px(18), inner.width, px(6))
        pygame.draw.rect(screen, EDGE, bar, border_radius=px(3))
        pygame.draw.rect(screen, GOOD, (bar.x, bar.y, max(bar.height, bar.width * rate), bar.height), border_radius=px(3))
        plot = pygame.Rect(inner.x, bar.bottom + px(12), inner.width, inner.bottom - bar.bottom - px(12))
        history = self.history[-120:]
        if len(history) > 1:
            low, high = history[0], max(history[-1], history[0] + 1)
            points = [(plot.x + plot.width * k / (len(history) - 1),
                       plot.bottom - plot.height * (v - low) / (high - low)) for k, v in enumerate(history)]
            area = pygame.Surface(plot.size, pygame.SRCALPHA)
            pygame.draw.polygon(area, (*ACCENT, 40), [(a - plot.x, b - plot.y) for a, b in points]
                                + [(plot.width, plot.height), (0, plot.height)])
            screen.blit(area, plot)
            pygame.draw.aalines(screen, ACCENT, False, points)
        text(screen, "small", "deliveries over time", (plot.x, plot.y - px(2)), FAINT)
        y += px(106)

        efficiency = metrics["efficiency"]
        chips = [("Conflicts avoided", env.collisions_avoided), ("Task swaps", env.tasks_swapped),
                 ("Efficiency", "–" if efficiency is None else f"{efficiency * 100:.0f}%")]
        chip_w = (width - 2 * gap) // 3
        for k, (label, value) in enumerate(chips):
            rect = self.card(screen, pygame.Rect(left + k * (chip_w + gap), y, chip_w, px(30)))
            text(screen, "small", label, (rect.x + px(10), rect.centery), MUTED, "midleft")
            text(screen, "label", value, (rect.right - px(10), rect.centery), TEXT, "midright")
        y += px(42)

        # Robot list fills the space above the legend
        footer = self.size[1] - px(56)
        box = self.card(screen, pygame.Rect(left, y, width, footer - px(68) - y))
        text(screen, "label", "ROBOTS", (box.x + px(14), box.y + px(12)), MUTED)
        row_h, y = px(30), box.y + px(34)
        rows = max(1, (box.bottom - px(8) - y) // row_h)
        shown = len(env.robots) if len(env.robots) <= rows else rows - 1
        for i in range(shown):
            mid, cx = y + row_h // 2, box.x + px(26)
            pygame.draw.circle(screen, robot_color(i), (cx, mid), px(11))
            text(screen, "label", i, (cx, mid), WHITE, "center")
            color = STATUS_COLORS[self.status[i]]
            label = self.fonts["label"].render(self.status[i].upper(), True, shade(color, 1.3))
            chip = pygame.Rect(cx + px(20), mid - px(10), label.get_width() + px(14), px(20))
            pygame.draw.rect(screen, shade(color, 0.32), chip, border_radius=chip.height // 2)
            screen.blit(label, label.get_rect(center=chip.center))
            task = env.assignments[i]
            if task is not None:
                badge = pygame.Rect(box.right - px(44), mid - px(10), px(30), px(20))
                pygame.draw.rect(screen, PRIORITY_COLORS[env.priority_of(task)], badge, border_radius=px(5))
                text(screen, "label", f"P{env.priority_of(task)}", badge.center, WHITE, "center")
                text(screen, "small", f"to {task[0]}, {task[1]}", (badge.x - px(8), mid), FAINT, "midright")
            y += row_h
        if shown < len(env.robots):
            text(screen, "small", f"+ {len(env.robots) - shown} more robots", (box.x + px(46), y + px(4)), MUTED)

        # Legend
        s = px(12)
        legend = [("Robot", "circle", ROBOT_COLORS[0]), ("Task P1–P3", "tasks", None), ("Obstacle", "circle", OBSTACLE),
                  ("Wall", "square", WALL_TOP), ("Danger next turn", "square", shade(OBSTACLE, 0.6)),
                  ("Planned path", "line", ROBOT_COLORS[0])]
        for k, (label, kind, color) in enumerate(legend):
            x, cy = left + (k % 3) * (width // 3), footer - px(58) + (k // 3) * px(24) + px(8)
            end = x + s
            if kind == "circle":
                pygame.draw.circle(screen, color, (x + s // 2, cy), s // 2 + 1)
            elif kind == "square":
                pygame.draw.rect(screen, color, (x, cy - s // 2, s, s), border_radius=px(3))
            elif kind == "line":
                pygame.draw.line(screen, color, (x, cy), (x + s, cy), px(3))
            else:
                for n in (1, 2, 3):
                    pygame.draw.rect(screen, PRIORITY_COLORS[n], (x + (n - 1) * (s + px(2)), cy - s // 2, s, s), border_radius=px(3))
                end = x + 3 * s + px(4)
            text(screen, "small", label, (end + px(8), cy), MUTED, "midleft")

        # Key hints, wrapping onto a second line when needed
        keys = [("Space", "pause"), ("N", "step"), ("R", "new"), ("+/−", "speed"),
                ("P", "paths"), ("D", "danger"), ("Esc", "quit")]
        x, y = left, footer + px(10)
        for key, action in keys:
            key_w = self.fonts["label"].size(key)[0] + px(10)
            if x + key_w + self.fonts["small"].size(action)[0] + px(8) > right:
                x, y = left, y + px(24)
            box = pygame.Rect(x, y - px(9), key_w, px(19))
            pygame.draw.rect(screen, EDGE, box, border_radius=px(4))
            text(screen, "label", key, box.center, TEXT, "center")
            x = text(screen, "small", action, (box.right + px(4), box.centery), MUTED, "midleft").right + px(10)
