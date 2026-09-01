import numpy as np


def _remove_wall(grid, cell1, cell2):
    r1, c1 = cell1
    r2, c2 = cell2
    # Determine direction and remove wall between cell1 and cell2
    if r1 == r2:
        if c1 < c2:
            grid[r1, c1, 1] = 0  # Right wall of cell1
            grid[r2, c2, 3] = 0  # Left wall of cell2
        else:
            grid[r1, c1, 3] = 0  # Left wall of cell1
            grid[r2, c2, 1] = 0  # Right wall of cell2
    elif c1 == c2:
        if r1 < r2:
            grid[r1, c1, 2] = 0  # Down wall of cell1
            grid[r2, c2, 0] = 0  # Up wall of cell2
        else:
            grid[r1, c1, 0] = 0  # Up wall of cell1
            grid[r2, c2, 2] = 0  # Down wall of cell2


def generate_maze(seed=None):
    rng = np.random.default_rng(seed)
    grid = np.ones((16, 16, 4), dtype=int)

    visited = np.zeros((16, 16), dtype=bool)
    stack = []

    r, c = 0, 0
    visited[r, c] = True
    stack.append((r, c))

    while stack:
        r, c = stack[-1]
        neighbours = []

        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < 16 and 0 <= nc < 16 and not visited[nr, nc]:
                neighbours.append((nr, nc))

        if neighbours:
            nr, nc = rng.choice(neighbours)
            _remove_wall(grid, (r, c), (nr, nc))
            visited[nr, nc] = True
            stack.append((nr, nc))
        else:
            stack.pop()

    # Force the central 2x2 goal pocket fully open (no internal walls)
    _remove_wall(grid, (7, 7), (7, 8))
    _remove_wall(grid, (8, 7), (8, 8))
    _remove_wall(grid, (7, 7), (8, 7))
    _remove_wall(grid, (7, 8), (8, 8))

    return grid


# ==========================================
# MAP SETTINGS
# ==========================================
# True  = Uses the same map every time (good for testing/tuning).
# False = Generates a completely new random map on every run.
USE_FIXED_MAP = False

if USE_FIXED_MAP:
    print("[Maze Generator] Loading fixed layout (Seed: 67)...")
    MAZE_GRID: np.ndarray = generate_maze(seed=67)
else:
    print("[Maze Generator] Generating random layout...")
    MAZE_GRID: np.ndarray = generate_maze(seed=None)
