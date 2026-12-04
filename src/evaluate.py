from allocation import assign_waiting_tasks
from navigation import plan_actions
from scenarios import make_main_scenario


def run(env, turns, net=None):
    """Run the world for `turns` turns; with a Q-network, RL picks each robot's move."""
    for _ in range(turns):
        assign_waiting_tasks(env)
        if net is None:
            env.step(plan_actions(env, env.assignments))
        else:
            from rl import choose   # imported here so rule-based runs do not need torch
            env.step(choose(env, net)[0])
    return env.metrics()


if __name__ == "__main__":
    results = run(make_main_scenario(), 60)
    for name, value in results.items():
        print(name, ":", value)
