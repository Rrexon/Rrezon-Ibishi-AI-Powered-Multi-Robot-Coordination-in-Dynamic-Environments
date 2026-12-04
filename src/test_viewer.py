import os

import pytest

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")   # no window needed
pygame = pytest.importorskip("pygame")

from maps import load_map
from scenarios import make_random_scenario
from viewer import Viewer


def run_viewer(env, turns, net=None):
    pygame.init()
    viewer = Viewer(env, seed=0, screen_size=(1366, 768), net=net)
    screen = pygame.display.set_mode(viewer.size)
    for turn in range(turns):
        viewer.step(turn * 300)
        viewer.draw(screen, turn * 300 + 120, paused=False, speed=3)
    return viewer


def test_viewer_runs_and_draws_a_random_world():
    env = make_random_scenario(seed=17, grid_size=12, n_robots=7, n_tasks=6, n_moving=6, task_rate=0.3)
    viewer = run_viewer(env, 40)
    assert env.turn == 40
    assert viewer.history[-1] == env.completed


def test_viewer_fits_the_screen_for_small_and_large_maps():
    for size in (8, 20, 50):
        env = make_random_scenario(seed=1, grid_size=size, n_walls=4)
        viewer = Viewer(env, 0, (1366, 768))
        assert viewer.size[0] <= 1366 and viewer.size[1] <= 768


def test_viewer_draws_a_map_file_with_overlays_off():
    path = os.path.join(os.path.dirname(__file__), "..", "maps", "warehouse.txt")
    viewer = run_viewer(load_map(path, seed=1, task_rate=0.1), 5)
    viewer.show_paths = viewer.show_danger = False
    viewer.draw(pygame.display.get_surface(), 2000, paused=True, speed=3)


def test_viewer_runs_with_an_rl_network():
    from rl import QNetwork
    env = make_random_scenario(seed=3, grid_size=10, n_robots=4)
    run_viewer(env, 10, net=QNetwork())
    assert env.turn == 10
