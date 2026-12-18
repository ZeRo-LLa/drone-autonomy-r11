from drone_autonomy.weighted_astar import GridMap, weighted_astar, simplify_path


def test_weighted_astar_finds_path_with_obstacle():
    # Порожня карта 10x10 з вертикальною стіною по центру
    data = [0] * 100
    for r in range(2, 8):
        data[r * 10 + 5] = 100
    grid = GridMap(10, 10, 0.5, 0.0, 0.0, data)
    path, expanded = weighted_astar(grid, (1, 5), (8, 5), weight=1.5)
    assert path is not None
    assert path[0] == (1, 5)
    assert path[-1] == (8, 5)
    assert expanded > 0


def test_simplify_path_removes_collinear():
    raw = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]
    assert simplify_path(raw) == [(0, 0), (2, 0), (2, 2)]
