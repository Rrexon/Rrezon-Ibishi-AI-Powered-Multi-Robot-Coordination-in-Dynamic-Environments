from benchmark import benchmark, summarize


def test_benchmark_records_runs_and_metrics():
    rows = benchmark(seeds=1, turns=2, grid_sizes=[8], robot_counts=[1],
                     task_counts=[1], obstacles=1)
    assert len(rows) == 1
    assert rows[0]["seed"] == 0
    assert rows[0]["grid_size"] == 8
    assert rows[0]["robots"] == 1
    assert rows[0]["initial_tasks"] == 1
    assert rows[0]["runtime_seconds"] >= 0
    assert "tasks_completed" in rows[0]
    summary = summarize(rows)
    assert len(summary) == 1
    assert summary[0]["runs"] == 1
