// Compile-verified copy of the CONTRACT.md example.
fn main() {
    use graph_search_rs::{dijkstra, Graph};
    let mut g = Graph::new(3);
    g.add_undirected_edge(0, 1, 10.0).unwrap();
    g.add_undirected_edge(0, 2, 5.0).unwrap(); g.add_undirected_edge(2, 1, 1.0).unwrap();
    assert_eq!(dijkstra(&g, 0).unwrap()[1], Some(6.0));
}
