"""Interactive viewer for the multi-robot coordination simulation.

    python main.py                                   # a new random world every run
    python main.py --seed 42                         # replay a world
    python main.py --map ../maps/warehouse.txt --task-rate 0.1
    python main.py --rl                              # moves picked by the trained RL policy

Keys: Space pause, N step, R new world, +/- speed, P paths, D danger zones, Esc quit.
"""

import argparse
import random

from maps import load_map
from scenarios import make_main_scenario, make_random_scenario


def parse_args():
    parser = argparse.ArgumentParser(description="Multi-robot coordination viewer")
    parser.add_argument("--seed", type=int, help="replay a specific world")
    parser.add_argument("--fixed", action="store_true", help="use the fixed demo world")
    parser.add_argument("--map", help="load the world from a text map file (see maps.py)")
    parser.add_argument("--size", type=int, default=20, help="random-world grid size")
    parser.add_argument("--robots", type=int, default=3)
    parser.add_argument("--tasks", type=int, default=3, help="starting task count")
    parser.add_argument("--walls", type=int, default=8, help="random wall segments")
    parser.add_argument("--obstacles", type=int, help="moving obstacles")
    parser.add_argument("--task-rate", type=float, help="chance of a task per turn")
    parser.add_argument("--corners", action="store_true", help="start robots near corners")
    parser.add_argument("--fps", type=float, default=3, help="simulation turns per second")
    parser.add_argument("--rl", action="store_true", help="use the trained RL policy")
    return parser.parse_args()


def make_environment(args, seed):
    if args.map:
        return load_map(args.map, seed=seed, task_rate=args.task_rate or 0.0)
    if args.fixed:
        return make_main_scenario(seed, args.obstacles or 0, args.task_rate or 0.0)
    return make_random_scenario(
        seed=seed,
        grid_size=args.size,
        n_robots=args.robots,
        n_tasks=args.tasks,
        n_walls=args.walls,
        n_moving=4 if args.obstacles is None else args.obstacles,
        task_rate=0.08 if args.task_rate is None else args.task_rate,
        random_starts=not args.corners,
    )


def main():
    args = parse_args()
    import pygame  # imported here so --help works without pygame installed
    from viewer import Viewer, use_real_pixels

    net = None
    if args.rl:
        from rl import load_policy
        from train import MODEL_PATH
        net = load_policy(MODEL_PATH)

    use_real_pixels()
    pygame.init()
    info = pygame.display.Info()

    def new_world(seed, show_paths=True, show_danger=True):
        print(f"World seed: {seed} (replay with --seed {seed})")
        return Viewer(make_environment(args, seed), seed, (info.current_w, info.current_h),
                      show_paths, show_danger, net)

    viewer = new_world(args.seed if args.seed is not None else random.randrange(10 ** 6))
    screen = pygame.display.set_mode(viewer.size)
    pygame.display.set_caption("Multi-Robot Coordination")
    clock = pygame.time.Clock()
    paused = False
    speed = max(0.5, args.fps)
    waited = 0.0

    while True:
        waited += clock.tick(60) / 1000
        now = pygame.time.get_ticks()
        for event in pygame.event.get():
            key = event.key if event.type == pygame.KEYDOWN else None
            if event.type == pygame.QUIT or key == pygame.K_ESCAPE:
                pygame.quit()
                return
            if key == pygame.K_SPACE:
                paused = not paused
            elif key == pygame.K_n and paused:
                viewer.step(now)
            elif key == pygame.K_r:
                viewer = new_world(random.randrange(10 ** 6), viewer.show_paths, viewer.show_danger)
            elif key == pygame.K_p:
                viewer.show_paths = not viewer.show_paths
            elif key == pygame.K_d:
                viewer.show_danger = not viewer.show_danger
            elif key in (pygame.K_PLUS, pygame.K_EQUALS, pygame.K_KP_PLUS):
                speed = min(30, speed + 1)
            elif key in (pygame.K_MINUS, pygame.K_KP_MINUS):
                speed = max(0.5, speed - 0.5)

        if paused:
            waited = 0.0
        while waited >= 1 / speed:
            viewer.step(now)
            waited -= 1 / speed

        viewer.draw(screen, now, paused, speed)
        pygame.display.flip()


if __name__ == "__main__":
    main()
