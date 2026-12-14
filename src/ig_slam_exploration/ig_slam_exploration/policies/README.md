# Exploration policies

[Registry and types](../policy_interface.py) · [Executive](../explorer_node.py) · [Launch instructions](../../README.md)

## Direct goal

[`random_walk`](random_walk.py) selects a row-major grid cell uniformly using the seeded context RNG. Eligible centers have value 0, known-obstacle clearance ≥ 0.25 m, distance in [0.75, 1.50] m and no blacklist match. Yaw faces the selected destination. An empty set returns `None`. The executive requests a path after selection.

## Frontier goals

[Shared generation](../frontiers.py) clusters free cells bordering unknown space. Clusters need at least four cells. Before selecting a representative, cells must pass clearance (≥ 0.25 m), robot distance (≥ 0.30 m) and blacklist checks. The executive validates paths and supplies reachable candidates with Nav2 path lengths in metres.

- [`random_frontier`](random_frontier.py) returns an original candidate with probability $1/N$ for each of $N$ reachable candidates.
- [`nearest_frontier`](nearest_frontier.py) selects the shortest available planned path.
- [`info_gain`](information_gain.py) maximizes $|U(c)|r^2/(L(c)+0.1)$ for positive path length $L(c)$, with resolution $r$ in metres per cell. [Raycasting](../raycasting.py) unions unknown grid cells across 360 evenly spaced rays out to 3.5 m. Rays continue through unknown cells and stop at value 100 or the grid boundary. Repeated cells count once. This is an area heuristic, without probabilistic occlusion or entropy estimation.

The registry also retains `temporary_goal` for infrastructure tests.
