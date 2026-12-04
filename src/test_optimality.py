from environment import Environment
from optimality import auction_costs, cost_table, optimal_cost


def test_brute_force_finds_the_cheapest_assignment():
    cost = [[5, 1],
            [2, 9],
            [4, 4]]
    assert optimal_cost(cost) == 3      # robot 1 -> task 0, robot 0 -> task 1


def test_greedy_auction_can_miss_the_optimum_and_swapping_repairs_it():
    # Robots at columns 0 and 3 of the top row. The urgent task at column 2 goes first,
    # to the closer robot 1 (1 move). Robot 0 must then go around robot 1 to reach
    # column 5 (7 moves): 8 in total. Robot 0 -> column 2, robot 1 -> column 5 is 2 + 2.
    env = Environment(6, set(), [(0, 0), (0, 3)], [(0, 2), (0, 5)],
                      priorities={(0, 2): 3})
    cost = cost_table(env)
    assert cost == [[2, 7], [1, 2]]
    assert auction_costs(env, cost) == (8, 4)
    assert optimal_cost(cost) == 4
