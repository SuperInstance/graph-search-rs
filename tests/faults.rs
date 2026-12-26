use graph_search_rs::*;

#[test]
fn astar_with_admissible_but_inconsistent_heuristic() {
    let mut g = Graph::new(4);
    for (u, v, w) in [(0, 1, 1.0), (0, 2, 3.0), (1, 2, 1.0), (2, 3, 5.0)] {
        g.add_directed_edge(u, v, w).unwrap();
    }
    let h = [0.0, 6.0, 0.0, 0.0];
    assert_eq!(astar(&g, 0, 3, |v| h[v]).unwrap(), Some(7.0));
}

#[test]
fn long_path_does_not_overflow_the_stack() {
    let n = 1_000_000;
    let mut g = Graph::new(n);
    for i in 0..n - 1 {
        g.add_directed_edge(i, i + 1, 1.0).unwrap();
    }
    assert_eq!(dfs(&g, 0).unwrap().len(), n);
    assert_eq!(tarjan_scc(&g).unwrap().len(), n);
}

#[test]
fn impossible_input_is_an_error() {
    let mut g = Graph::new(2);
    assert!(g.add_directed_edge(0, 2, 1.0).is_err());
    assert!(g.add_directed_edge(0, 1, f64::NAN).is_err());
    g.add_directed_edge(0, 1, -1.0).unwrap();
    assert!(dijkstra(&g, 0).is_err());
    assert!(dijkstra_with_path(&g, 0).is_err());
    assert!(astar(&g, 0, 1, |_| 0.0).is_err());
    assert!(bellman_ford(&g, 0).is_ok());
    assert!(bfs(&g, 2).is_err());
    assert!(bellman_ford(&g, 9).is_err());
    g.adj[1].push(Edge::new(7, 1.0));
    assert!(topological_sort(&g).is_err());
    let mut big = Graph::new(3);
    big.add_directed_edge(0, 1, f64::MAX).unwrap();
    big.add_directed_edge(1, 2, f64::MAX).unwrap();
    assert_eq!(dijkstra(&big, 0), Err(GraphError::Overflow));
    assert_eq!(bellman_ford(&big, 0), Err(GraphError::Overflow));
}

#[test]
fn negative_overflow_without_a_cycle_is_overflow() {
    let mut g = Graph::new(3);
    g.add_directed_edge(0, 1, -1e308).unwrap();
    g.add_directed_edge(1, 2, -1e308).unwrap();
    assert_eq!(bellman_ford(&g, 0), Err(GraphError::Overflow));
}
