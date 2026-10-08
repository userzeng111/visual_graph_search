# Visual Graph Search

A PyGame-based visualization tool for graph search algorithms. Supports 8 global pathfinding algorithms, 3 local obstacle-avoidance planners, dynamic obstacles, and real-time motion simulation.

The UI is in Chinese; window is fixed at 1180×760. For chinese version see [README.md](README.md).

The maintained documentation for the Python demo is the Chinese `README.md`, this English `README_en.md`, and the Chinese `docx/二维寻路算法技术原理.md`. The current repository does not include a Spanish README.

![](images/demo.gif)

## Project structure

| File | Purpose |
|---|---|
| `runner.py` | Entry point — UI, event loop, and simulation main loop |
| `board.py` | Grid map, dynamic obstacles, and four-neighbor trajectory expansion |
| `solver.py` | Generic graph search framework with 8 algorithms |
| `local_planner.py` | Discrete DWA local planner |
| `frenet_planner.py` | Frenet-Lattice local planner |
| `hybrid_astar.py` | Simplified Hybrid A\* recovery planner |
| `ui_metrics.py` | Algorithm timing statistics |
| `tests/` | 15 unit tests covering all planners and map generation |

## Current features

- 8 selectable global planners; 3 local planners (DWA, Frenet-Lattice, Hybrid A\*) with one-click switching.
- Map-size presets: `25×25`, `50×50`, `75×75`, `100×100`.
- Two map generation modes: **Effective random** (20% wall density, up to 60 retries, guarantees Manhattan distance ≥ max(12, 1.2×max_dim) and static reachability) and **Standard demo** (seed `20260714`, reproducible).
- Configurable dynamic-obstacle count (`1–12`), placed as crossing trajectories along the global path; obstacles move and bounce off walls each simulation step.
- Persistent executed trajectory (bright green) independent of global path (yellow) and local predicted trajectory (cyan), allowing plan-vs-actual comparison.
- Automatic Hybrid A\* fallback when DWA or Frenet-Lattice fails; simulation pauses if recovery also fails.
- Latest global planning result (algorithm, path length, elapsed ms) displayed at bottom.

### Color legend (matches actual RGB values)

| Color | RGB | Meaning |
|---|---|---|
| Dark blue | `(12, 15, 22)` | Empty cell |
| Gray | `(71, 77, 91)` | Static obstacle |
| Orange | `(255, 119, 78)` | Dynamic obstacle |
| Green | `(93, 220, 128)` | Source |
| Red | `(255, 98, 118)` | Target |
| White | `(245, 245, 245)` | Robot |
| Blue | `(56, 83, 116)` | Global search coverage |
| Yellow | `(255, 207, 64)` | Global reference path |
| Purple | `(118, 68, 130)` | Local candidate coverage |
| Cyan | `(89, 220, 255)` | Local predicted trajectory |
| Bright green | `(91, 235, 176)` | Executed trajectory |

### Global planners

| Name | ID | Type | Wikipedia |
|---|---|---|---|
| Depth-first search | `DFS` | Uninformed | https://en.wikipedia.org/wiki/Depth-first_search |
| Breadth-first search | `BFS` | Uninformed | https://en.wikipedia.org/wiki/Breadth-first_search |
| Greedy best-first | `GREEDY_BFS` | Informed | https://en.wikipedia.org/wiki/Best-first_search |
| A\* | `A_STAR` | Informed | https://en.wikipedia.org/wiki/A*_search_algorithm |
| Bidirectional BFS | `BIDIRECTIONAL_BFS` | Uninformed | https://en.wikipedia.org/wiki/Bidirectional_search |
| Dijkstra | `DIJKSTRA` | Shortest path | https://en.wikipedia.org/wiki/Dijkstra%27s_algorithm |
| IDA\* | `IDA_STAR` | Informed | https://en.wikipedia.org/wiki/Iterative_deepening_A* |
| JPS | `JPS` | Grid search | https://en.wikipedia.org/wiki/Jump_point_search |

> **JPS note**: Original JPS relies on 8-direction grids with diagonal pruning. This project uses 4-direction movement only, so JPS degrades to a conservative A\* compatible with the 4-direction model, guaranteeing correct results. Full JPS acceleration requires extending the action model to 8 directions.

### Local planners

| Name | Principle | Parameters |
|---|---|---|
| `DWA` | Samples four orthogonal directions, predicts 4 cells each; scores by target proximity (−8×dist), progress (+2×steps), obstacle clearance (+1.5×min(clearance,6)) | horizon=4, lookahead=8 |
| `Frenet-Lattice` | Uses global path as reference line, samples lateral offsets −3 to +3 with smooth candidates; selects by terminal error, lateral offset, smoothness, and obstacle clearance | horizon=8, offsets=±3 |
| `Hybrid A\*` | A\* search over 8-direction heading state space; automatically invoked when DWA or Frenet-Lattice fails; also selectable directly | Euclidean heuristic |

All executed trajectories follow four-neighbor constraints. Diagonal internal candidates are expanded into safe orthogonal sequences (vertical-then-horizontal preferred; horizontal-then-vertical as fallback). A candidate is rejected only if both sequences are blocked.

## Getting started

### Prerequisites

Python 3.7+ and `pygame`.

### Installation

```bash
$ git clone https://github.com/nahueespinosa/visual_search.git
$ pip install -r requirements.txt
```

### Usage

```bash
$ python runner.py
```

### Running tests

```bash
$ python -m unittest discover -s tests -v
# 15 tests covering solver, local planner, Frenet, Hybrid A*, UI stats, and map generation
```

## UI reference

### Right panel (top to bottom)

| Control | Action |
|---|---|
| Global algorithm buttons (8, 2-column) | Select global algorithm; current selection highlighted |
| Map size buttons (4) | Switch 25×25 / 50×50 / 75×75 / 100×100 |
| **有效随机** (Effective random) | Generate random map: distant endpoints, 20% wall density, reachability guaranteed |
| **标准演示** (Standard demo) | Reproducible demo map with seed 20260714 |
| **计算全局** (Calculate global) | Run selected global algorithm on current map |
| **动态数量** (Dynamic count) | Click then type 1–12 (Backspace to edit, auto-validated ≤12) |
| Local planner button | Cycle DWA → Frenet-Lattice → Hybrid A\* |
| **启动/暂停** (Start/Pause) | Start or pause simulation |
| **清除显示** (Clear display) | Clear global path and search display |

### Mouse

- Left-click grid cells to toggle static walls (clears current path).
- Left-click panel buttons to trigger actions.

### Keyboard

- After clicking **动态数量**, type digits (1–12), Backspace to delete. Click elsewhere or leave empty defaults to 3.

### Simulation

- Step interval: **260ms** (~3.8 FPS). Each step: move dynamic obstacles → local planning → robot executes first cell.
- Dynamic obstacles move perpendicular to the path direction, bouncing off walls and boundaries.
- Robot stops automatically at target; simulation pauses if no safe trajectory is found.

## Details

Data is internally represented as a graph. Each node is a grid state; the goal is to find a path from source to target.

![](images/graph.png)

`solver.py` provides an abstract search framework: one `Solver` class, different Frontier types yield different search behaviors.

```python
# Algorithm determines the frontier type
frontier = (
    StackFrontier()
    if algorithm == self.DFS
    else QueueFrontier()
    if algorithm == self.BFS
    else GreedyFrontier(lambda node: self.environment.cost_to_target(node.state))
    if algorithm == self.GREEDY_BFS
    else GreedyFrontier(
        lambda node: self.environment.cost_to_target(node.state) + node.cost_from_source
    )
)
```

| Frontier | Structure | Expansion strategy | Algorithms |
|---|---|---|---|
| `StackFrontier` | Stack (LIFO) | Deepest node | DFS |
| `QueueFrontier` | Queue (FIFO) | Shallowest node | BFS |
| `GreedyFrontier` | Priority queue | Lowest-cost node | Greedy BFS, A\*, Dijkstra |

The heuristic function is Manhattan distance: `h = |x₁−x₂| + |y₁−y₂|`.

## Acknowledgements

This project was inspired by the [CS50 course "Introduction to Artificial Intelligence with Python"](https://cs50.harvard.edu/ai/2020/).
