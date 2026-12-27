# Changelog
## 0.2.0

Breaking:

- Every algorithm and both `add_*_edge` methods return `Result<_, GraphError>`. Bad node numbers and NaN or infinite weights are errors; Dijkstra and A* refuse negative weights; a negative cycle or a cyclic topological sort is an error instead of `None`.
- Licence is MIT only.

Fixed:

- A* could return a path that was too long with an admissible but inconsistent heuristic.
- `bellman_ford` reports a path length that overflows as `Overflow`, not as a negative cycle.
- `dfs` and `tarjan_scc` overflowed the stack on long paths.
- Dijkstra now uses a binary heap.

## [0.1.0] - 2026-06-08
### Added
- Initial release
