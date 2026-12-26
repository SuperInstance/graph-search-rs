#![doc = include_str!("../README.md")]

use std::cmp::Reverse;
use std::collections::{BinaryHeap, VecDeque};

/// A weighted edge in a graph.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge {
    /// Target node index.
    pub to: usize,
    /// Edge weight (can be negative for Bellman-Ford).
    pub weight: f64,
}

impl Edge {
    /// Create a new edge.
    pub fn new(to: usize, weight: f64) -> Self {
        Self { to, weight }
    }
}

/// Why a graph operation was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphError {
    /// A start, goal or edge endpoint is not a node of the graph.
    NodeOutOfRange(usize),
    /// An edge weight is NaN or infinite, or negative where that is not allowed.
    BadWeight,
    /// `node_count` and the length of `adj` differ.
    Malformed,
    /// A path length is too large for `f64`.
    Overflow,
    /// A negative cycle is reachable from the source.
    NegativeCycle,
    /// The graph has a cycle, so it has no topological order.
    Cycle,
}

impl std::fmt::Display for GraphError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NodeOutOfRange(n) => write!(f, "node {n} is not in the graph"),
            Self::BadWeight => f.write_str("edge weight is not allowed"),
            Self::Malformed => f.write_str("node_count does not match the adjacency list"),
            Self::Overflow => f.write_str("path length overflows"),
            Self::NegativeCycle => f.write_str("negative cycle"),
            Self::Cycle => f.write_str("graph has a cycle"),
        }
    }
}

impl std::error::Error for GraphError {}

/// Graph represented as adjacency list.
#[derive(Clone, Debug)]
pub struct Graph {
    /// Number of nodes in the graph.
    pub node_count: usize,
    /// Adjacency list: `adj[u]` contains edges from node `u`.
    pub adj: Vec<Vec<Edge>>,
}

impl Graph {
    /// Create a new graph with `n` nodes and no edges. Memory is proportional to
    /// `n`, so check a size that comes from outside before passing it here.
    pub fn new(n: usize) -> Self {
        Self {
            node_count: n,
            adj: vec![vec![]; n],
        }
    }

    /// Add a directed edge from `u` to `v` with a finite `weight`.
    pub fn add_directed_edge(&mut self, u: usize, v: usize, weight: f64) -> Result<(), GraphError> {
        self.node(u)?;
        self.node(v)?;
        if !weight.is_finite() {
            return Err(GraphError::BadWeight);
        }
        self.adj
            .get_mut(u)
            .ok_or(GraphError::Malformed)?
            .push(Edge::new(v, weight));
        Ok(())
    }

    /// Add an undirected edge between `u` and `v` with a finite `weight`.
    pub fn add_undirected_edge(
        &mut self,
        u: usize,
        v: usize,
        weight: f64,
    ) -> Result<(), GraphError> {
        self.add_directed_edge(u, v, weight)?;
        self.add_directed_edge(v, u, weight)
    }

    fn node(&self, v: usize) -> Result<(), GraphError> {
        if v < self.node_count {
            Ok(())
        } else {
            Err(GraphError::NodeOutOfRange(v))
        }
    }

    /// The fields are public, so each algorithm checks them first.
    fn check(&self, weight_ok: impl Fn(f64) -> bool) -> Result<(), GraphError> {
        if self.adj.len() != self.node_count {
            return Err(GraphError::Malformed);
        }
        for edge in self.adj.iter().flatten() {
            self.node(edge.to)?;
            if !weight_ok(edge.weight) {
                return Err(GraphError::BadWeight);
            }
        }
        Ok(())
    }
}

fn sum(a: f64, b: f64) -> Result<f64, GraphError> {
    let c = a + b;
    if c.is_finite() {
        Ok(c)
    } else {
        Err(GraphError::Overflow)
    }
}

/// Breadth-first search returning visitation order from `start`.
pub fn bfs(graph: &Graph, start: usize) -> Result<Vec<usize>, GraphError> {
    graph.check(|_| true)?;
    graph.node(start)?;
    let mut visited = vec![false; graph.node_count];
    let mut order = Vec::new();
    let mut queue = VecDeque::new();

    visited[start] = true;
    queue.push_back(start);

    while let Some(node) = queue.pop_front() {
        order.push(node);
        for edge in &graph.adj[node] {
            if !visited[edge.to] {
                visited[edge.to] = true;
                queue.push_back(edge.to);
            }
        }
    }
    Ok(order)
}

/// BFS that computes shortest hop distances from `start`.
///
/// `dist[v]` is the minimum number of edges from `start` to `v`, or `None` if
/// unreachable.
pub fn bfs_distances(graph: &Graph, start: usize) -> Result<Vec<Option<usize>>, GraphError> {
    let order = bfs(graph, start)?;
    let mut dist = vec![None; graph.node_count];
    dist[start] = Some(0);
    for u in order {
        if let Some(d) = dist[u] {
            for edge in &graph.adj[u] {
                if dist[edge.to].is_none() {
                    dist[edge.to] = Some(d + 1);
                }
            }
        }
    }
    Ok(dist)
}

/// Depth-first search returning nodes in preorder from `start`.
pub fn dfs(graph: &Graph, start: usize) -> Result<Vec<usize>, GraphError> {
    graph.check(|_| true)?;
    graph.node(start)?;
    let mut visited = vec![false; graph.node_count];
    let mut order = vec![start];
    visited[start] = true;
    let mut stack = vec![(start, 0)];
    while let Some(top) = stack.last_mut() {
        let (node, next) = *top;
        top.1 += 1;
        match graph.adj[node].get(next) {
            Some(edge) if !visited[edge.to] => {
                visited[edge.to] = true;
                order.push(edge.to);
                stack.push((edge.to, 0));
            }
            Some(_) => {}
            None => {
                stack.pop();
            }
        }
    }
    Ok(order)
}

/// Distances and predecessors of a shortest path search.
pub type Paths = (Vec<Option<f64>>, Vec<Option<usize>>);

/// A heap key ordering non-negative finite distances.
fn key(d: f64) -> u64 {
    // `+ 0.0` turns -0.0 into 0.0, whose bit pattern is zero.
    (d + 0.0).to_bits()
}

/// Dijkstra's algorithm for single-source shortest paths.
///
/// `None` means unreachable. Fails on a negative or non-finite weight.
pub fn dijkstra(graph: &Graph, source: usize) -> Result<Vec<Option<f64>>, GraphError> {
    Ok(dijkstra_with_path(graph, source)?.0)
}

/// Dijkstra's algorithm that also returns predecessor information.
///
/// `predecessors[v]` is the node before `v` on a shortest path from `source`, or
/// `None` if `v` is the source or unreachable.
pub fn dijkstra_with_path(graph: &Graph, source: usize) -> Result<Paths, GraphError> {
    graph.check(|w| w.is_finite() && w >= 0.0)?;
    graph.node(source)?;
    let mut dist: Vec<Option<f64>> = vec![None; graph.node_count];
    let mut pred: Vec<Option<usize>> = vec![None; graph.node_count];
    let mut done = vec![false; graph.node_count];
    dist[source] = Some(0.0);
    let mut heap = BinaryHeap::from([Reverse((key(0.0), source))]);

    while let Some(Reverse((bits, u))) = heap.pop() {
        if done[u] {
            continue;
        }
        done[u] = true;
        let d = f64::from_bits(bits);
        for edge in &graph.adj[u] {
            if done[edge.to] {
                continue;
            }
            let new_dist = sum(d, edge.weight)?;
            if dist[edge.to].map_or(true, |old| new_dist < old) {
                dist[edge.to] = Some(new_dist);
                pred[edge.to] = Some(u);
                heap.push(Reverse((key(new_dist), edge.to)));
            }
        }
    }
    Ok((dist, pred))
}

/// Bellman-Ford algorithm for single-source shortest paths.
///
/// Handles negative edge weights. Fails with [`GraphError::NegativeCycle`] if one
/// is reachable from `source`. Weights are summed in floating point, so a cycle
/// whose exact total is zero may be reported either way.
pub fn bellman_ford(graph: &Graph, source: usize) -> Result<Vec<Option<f64>>, GraphError> {
    graph.check(f64::is_finite)?;
    graph.node(source)?;
    let n = graph.node_count;
    let mut dist: Vec<Option<f64>> = vec![None; n];
    dist[source] = Some(0.0);

    // After n - 1 rounds nothing can improve unless there is a negative cycle.
    for _ in 0..n {
        let mut changed = false;
        for u in 0..n {
            for edge in &graph.adj[u] {
                let Some(du) = dist[u] else { break };
                let new_dist = sum(du, edge.weight);
                // A sum that runs off the low end is a cycle, not a long path.
                let new_dist = match new_dist {
                    Err(e) if du + edge.weight > 0.0 => return Err(e),
                    Err(_) => return Err(GraphError::NegativeCycle),
                    Ok(v) => v,
                };
                if dist[edge.to].map_or(true, |old| new_dist < old) {
                    dist[edge.to] = Some(new_dist);
                    changed = true;
                }
            }
        }
        if !changed {
            return Ok(dist);
        }
    }
    Err(GraphError::NegativeCycle)
}

/// A* search: the shortest distance from `start` to `goal`, or `None` if there is
/// no path.
///
/// `heuristic(v)` must be admissible: never more than the true distance from `v`
/// to `goal`. With one that overestimates, the answer may be too long. It need not
/// be consistent; if it turns out not to be (or returns NaN), the search is redone
/// with [`dijkstra`]. Fails on a negative or non-finite weight.
pub fn astar<F>(
    graph: &Graph,
    start: usize,
    goal: usize,
    heuristic: F,
) -> Result<Option<f64>, GraphError>
where
    F: Fn(usize) -> f64,
{
    graph.check(|w| w.is_finite() && w >= 0.0)?;
    graph.node(start)?;
    graph.node(goal)?;
    let mut dist: Vec<f64> = vec![f64::INFINITY; graph.node_count];
    let mut closed = vec![false; graph.node_count];
    dist[start] = 0.0;

    for _ in 0..graph.node_count {
        // Find open node with minimum f = dist + heuristic
        let mut u = None;
        let mut min_f = f64::INFINITY;
        for v in 0..graph.node_count {
            if !closed[v] && dist[v].is_finite() {
                let f = dist[v] + heuristic(v);
                if f < min_f {
                    min_f = f;
                    u = Some(v);
                }
            }
        }
        let Some(u) = u else { break };
        if u == goal {
            return Ok(Some(dist[u]));
        }
        closed[u] = true;

        for edge in &graph.adj[u] {
            let new_dist = sum(dist[u], edge.weight)?;
            if new_dist < dist[edge.to] {
                if closed[edge.to] {
                    return Ok(dijkstra(graph, start)?[goal]);
                }
                dist[edge.to] = new_dist;
            }
        }
    }

    // The goal was never chosen: unreachable, or the heuristic hid it.
    Ok(dijkstra(graph, start)?[goal])
}

/// Topological sort using Kahn's algorithm. Fails with [`GraphError::Cycle`] if
/// there is no order.
pub fn topological_sort(graph: &Graph) -> Result<Vec<usize>, GraphError> {
    graph.check(|_| true)?;
    let n = graph.node_count;
    let mut in_degree = vec![0usize; n];
    for edge in graph.adj.iter().flatten() {
        in_degree[edge.to] += 1;
    }

    let mut queue: VecDeque<usize> = (0..n).filter(|&v| in_degree[v] == 0).collect();
    let mut order = Vec::new();
    while let Some(u) = queue.pop_front() {
        order.push(u);
        for edge in &graph.adj[u] {
            in_degree[edge.to] -= 1;
            if in_degree[edge.to] == 0 {
                queue.push_back(edge.to);
            }
        }
    }

    if order.len() == n {
        Ok(order)
    } else {
        Err(GraphError::Cycle)
    }
}

/// Tarjan's algorithm for strongly connected components, returned in reverse
/// topological order.
pub fn tarjan_scc(graph: &Graph) -> Result<Vec<Vec<usize>>, GraphError> {
    graph.check(|_| true)?;
    let n = graph.node_count;
    let mut counter = 0usize;
    let mut indices = vec![None::<usize>; n];
    let mut lowlinks = vec![0usize; n];
    let mut on_stack = vec![false; n];
    let mut stack = Vec::new();
    let mut sccs = Vec::new();
    // (node, next edge to look at), in place of recursion.
    let mut work: Vec<(usize, usize)> = Vec::new();

    for root in 0..n {
        if indices[root].is_some() {
            continue;
        }
        work.push((root, 0));
        while let Some(top) = work.last_mut() {
            let (v, next) = *top;
            top.1 += 1;
            if next == 0 {
                indices[v] = Some(counter);
                lowlinks[v] = counter;
                counter += 1;
                stack.push(v);
                on_stack[v] = true;
            }
            if let Some(edge) = graph.adj[v].get(next) {
                match indices[edge.to] {
                    None => work.push((edge.to, 0)),
                    Some(i) if on_stack[edge.to] => lowlinks[v] = lowlinks[v].min(i),
                    Some(_) => {}
                }
                continue;
            }
            work.pop();
            if let Some(&(parent, _)) = work.last() {
                lowlinks[parent] = lowlinks[parent].min(lowlinks[v]);
            }
            if Some(lowlinks[v]) == indices[v] {
                let mut scc = Vec::new();
                while let Some(w) = stack.pop() {
                    on_stack[w] = false;
                    scc.push(w);
                    if w == v {
                        break;
                    }
                }
                sccs.push(scc);
            }
        }
    }
    Ok(sccs)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_linear_graph(n: usize) -> Graph {
        let mut g = Graph::new(n);
        for i in 0..n.saturating_sub(1) {
            g.add_directed_edge(i, i + 1, 1.0).unwrap();
        }
        g
    }

    // === BFS Tests ===

    #[test]
    fn test_bfs_linear() {
        let g = make_linear_graph(5);
        let order = bfs(&g, 0).unwrap();
        assert_eq!(order, vec![0, 1, 2, 3, 4]);
    }

    #[test]
    fn test_bfs_single() {
        let g = Graph::new(1);
        assert_eq!(bfs(&g, 0).unwrap(), vec![0]);
    }

    #[test]
    fn test_bfs_disconnected() {
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(2, 3, 1.0).unwrap();
        let order = bfs(&g, 0).unwrap();
        assert_eq!(order, vec![0, 1]); // 2, 3 unreachable
    }

    #[test]
    fn test_bfs_distances() {
        let mut g = Graph::new(4);
        g.add_undirected_edge(0, 1, 1.0).unwrap();
        g.add_undirected_edge(0, 2, 1.0).unwrap();
        g.add_undirected_edge(1, 3, 1.0).unwrap();
        let dist = bfs_distances(&g, 0).unwrap();
        assert_eq!(dist[0], Some(0));
        assert_eq!(dist[1], Some(1));
        assert_eq!(dist[2], Some(1));
        assert_eq!(dist[3], Some(2));
    }

    #[test]
    fn test_bfs_cycle() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 2, 1.0).unwrap();
        g.add_directed_edge(2, 0, 1.0).unwrap();
        let order = bfs(&g, 0).unwrap();
        assert_eq!(order.len(), 3);
        assert_eq!(order[0], 0);
    }

    // === DFS Tests ===

    #[test]
    fn test_dfs_linear() {
        let g = make_linear_graph(5);
        let order = dfs(&g, 0).unwrap();
        assert_eq!(order, vec![0, 1, 2, 3, 4]);
    }

    #[test]
    fn test_dfs_single() {
        let g = Graph::new(1);
        assert_eq!(dfs(&g, 0).unwrap(), vec![0]);
    }

    #[test]
    fn test_dfs_tree() {
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(0, 2, 1.0).unwrap();
        g.add_directed_edge(1, 3, 1.0).unwrap();
        let order = dfs(&g, 0).unwrap();
        assert_eq!(order[0], 0);
        // Should visit deep into one branch before the other
        assert_eq!(order.len(), 4);
    }

    #[test]
    fn test_dfs_disconnected() {
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(2, 3, 1.0).unwrap();
        let order = dfs(&g, 0).unwrap();
        assert_eq!(order, vec![0, 1]);
    }

    // === Dijkstra Tests ===

    #[test]
    fn test_dijkstra_simple() {
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(0, 2, 4.0).unwrap();
        g.add_directed_edge(1, 2, 2.0).unwrap();
        g.add_directed_edge(2, 3, 1.0).unwrap();
        let dist = dijkstra(&g, 0).unwrap();
        assert_eq!(dist[0], Some(0.0));
        assert_eq!(dist[1], Some(1.0));
        assert_eq!(dist[2], Some(3.0)); // 0->1->2
        assert_eq!(dist[3], Some(4.0));
    }

    #[test]
    fn test_dijkstra_single() {
        let g = Graph::new(1);
        let dist = dijkstra(&g, 0).unwrap();
        assert_eq!(dist[0], Some(0.0));
    }

    #[test]
    fn test_dijkstra_unreachable() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        let dist = dijkstra(&g, 0).unwrap();
        assert_eq!(dist[0], Some(0.0));
        assert_eq!(dist[1], Some(1.0));
        assert_eq!(dist[2], None);
    }

    #[test]
    fn test_dijkstra_with_path() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 2, 2.0).unwrap();
        let (dist, pred) = dijkstra_with_path(&g, 0).unwrap();
        assert_eq!(dist[2], Some(3.0));
        assert_eq!(pred[2], Some(1));
        assert_eq!(pred[1], Some(0));
        assert_eq!(pred[0], None);
    }

    // === Bellman-Ford Tests ===

    #[test]
    fn test_bellman_ford_simple() {
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(0, 2, 4.0).unwrap();
        g.add_directed_edge(1, 2, 2.0).unwrap();
        g.add_directed_edge(2, 3, 1.0).unwrap();
        let dist = bellman_ford(&g, 0).unwrap();
        assert_eq!(dist[0], Some(0.0));
        assert_eq!(dist[1], Some(1.0));
        assert_eq!(dist[2], Some(3.0));
        assert_eq!(dist[3], Some(4.0));
    }

    #[test]
    fn test_bellman_ford_negative_edges() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 2, -2.0).unwrap();
        let dist = bellman_ford(&g, 0).unwrap();
        assert_eq!(dist[2], Some(-1.0));
    }

    #[test]
    fn test_bellman_ford_negative_cycle() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 2, -3.0).unwrap();
        g.add_directed_edge(2, 1, 1.0).unwrap();
        assert_eq!(bellman_ford(&g, 0), Err(GraphError::NegativeCycle));
    }

    #[test]
    fn test_bellman_ford_unreachable() {
        let g = Graph::new(3);
        let dist = bellman_ford(&g, 0).unwrap();
        assert_eq!(dist[0], Some(0.0));
        assert_eq!(dist[1], None);
    }

    // === A* Tests ===

    #[test]
    fn test_astar_simple() {
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(0, 2, 4.0).unwrap();
        g.add_directed_edge(1, 2, 2.0).unwrap();
        g.add_directed_edge(2, 3, 1.0).unwrap();
        let dist = astar(&g, 0, 3, |_| 0.0).unwrap().unwrap(); // Dijkstra-like
        assert!((dist - 4.0).abs() < 1e-9);
    }

    #[test]
    fn test_astar_grid() {
        // 3x3 grid, find path from (0,0) to (2,2)
        let mut g = Graph::new(9);
        for r in 0..3 {
            for c in 0..3 {
                let u = r * 3 + c;
                if c < 2 {
                    g.add_undirected_edge(u, u + 1, 1.0).unwrap();
                }
                if r < 2 {
                    g.add_undirected_edge(u, u + 3, 1.0).unwrap();
                }
            }
        }
        let h = |v: usize| {
            let r = v / 3;
            let c = v % 3;
            ((2 - r) as f64 + (2 - c) as f64) as f64
        };
        let dist = astar(&g, 0, 8, h).unwrap().unwrap();
        assert!((dist - 4.0).abs() < 1e-9);
    }

    #[test]
    fn test_astar_unreachable() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        assert_eq!(astar(&g, 0, 2, |_| 0.0), Ok(None));
    }

    #[test]
    fn test_astar_start_is_goal() {
        let g = Graph::new(3);
        assert_eq!(astar(&g, 1, 1, |_| 0.0), Ok(Some(0.0)));
    }

    // === Topological Sort Tests ===

    #[test]
    fn test_topo_linear() {
        let g = make_linear_graph(4);
        let order = topological_sort(&g).unwrap();
        assert_eq!(order, vec![0, 1, 2, 3]);
    }

    #[test]
    fn test_topo_diamond() {
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(0, 2, 1.0).unwrap();
        g.add_directed_edge(1, 3, 1.0).unwrap();
        g.add_directed_edge(2, 3, 1.0).unwrap();
        let order = topological_sort(&g).unwrap();
        assert_eq!(order[0], 0);
        assert_eq!(order[3], 3);
        // 1 and 2 can be in either order
    }

    #[test]
    fn test_topo_cycle() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 2, 1.0).unwrap();
        g.add_directed_edge(2, 0, 1.0).unwrap();
        assert_eq!(topological_sort(&g), Err(GraphError::Cycle));
    }

    #[test]
    fn test_topo_validity() {
        let mut g = Graph::new(6);
        g.add_directed_edge(5, 2, 1.0).unwrap();
        g.add_directed_edge(5, 0, 1.0).unwrap();
        g.add_directed_edge(4, 0, 1.0).unwrap();
        g.add_directed_edge(4, 1, 1.0).unwrap();
        g.add_directed_edge(2, 3, 1.0).unwrap();
        g.add_directed_edge(3, 1, 1.0).unwrap();
        let order = topological_sort(&g).unwrap();
        // Verify: for every edge u->v, u comes before v
        let pos: Vec<usize> = {
            let mut p = vec![0; 6];
            for (i, &node) in order.iter().enumerate() {
                p[node] = i;
            }
            p
        };
        for u in 0..6 {
            for edge in &g.adj[u] {
                assert!(pos[u] < pos[edge.to], "Invalid topological order");
            }
        }
    }

    // === Tarjan SCC Tests ===

    #[test]
    fn test_tarjan_single_node() {
        let g = Graph::new(1);
        let sccs = tarjan_scc(&g).unwrap();
        assert_eq!(sccs.len(), 1);
        assert_eq!(sccs[0], vec![0]);
    }

    #[test]
    fn test_tarjan_no_edges() {
        let g = Graph::new(3);
        let sccs = tarjan_scc(&g).unwrap();
        assert_eq!(sccs.len(), 3);
    }

    #[test]
    fn test_tarjan_single_cycle() {
        let mut g = Graph::new(3);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 2, 1.0).unwrap();
        g.add_directed_edge(2, 0, 1.0).unwrap();
        let sccs = tarjan_scc(&g).unwrap();
        assert_eq!(sccs.len(), 1);
        assert_eq!(sccs[0].len(), 3);
    }

    #[test]
    fn test_tarjan_two_sccs() {
        let mut g = Graph::new(4);
        // SCC 1: 0 -> 1 -> 0
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 0, 1.0).unwrap();
        // SCC 2: 2 -> 3 -> 2
        g.add_directed_edge(2, 3, 1.0).unwrap();
        g.add_directed_edge(3, 2, 1.0).unwrap();
        let sccs = tarjan_scc(&g).unwrap();
        assert_eq!(sccs.len(), 2);
        for scc in &sccs {
            assert_eq!(scc.len(), 2);
        }
    }

    #[test]
    fn test_tarjan_dag() {
        let g = make_linear_graph(4);
        let sccs = tarjan_scc(&g).unwrap();
        assert_eq!(sccs.len(), 4); // Each node is its own SCC
    }

    #[test]
    fn test_tarjan_mixed() {
        // 0->1->2->1 (SCC: {1,2}), 0->3 (singleton)
        let mut g = Graph::new(4);
        g.add_directed_edge(0, 1, 1.0).unwrap();
        g.add_directed_edge(1, 2, 1.0).unwrap();
        g.add_directed_edge(2, 1, 1.0).unwrap();
        g.add_directed_edge(0, 3, 1.0).unwrap();
        let sccs = tarjan_scc(&g).unwrap();
        // Should have 3 SCCs: {0}, {1,2}, {3}
        assert_eq!(sccs.len(), 3);
        let scc_sizes: Vec<usize> = sccs.iter().map(|s| s.len()).collect();
        assert!(scc_sizes.contains(&2));
        assert_eq!(scc_sizes.iter().filter(|&&s| s == 1).count(), 2);
    }
}
