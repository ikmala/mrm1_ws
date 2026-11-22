import numpy as np

from mrm1_semantic_mapping.dbl_gng import DBLGrowingNeuralGas


def test_fit_creates_connected_graph_for_line_cloud():
    x = np.linspace(0.0, 1.0, 400)
    points = np.column_stack((x, np.zeros_like(x), np.zeros_like(x)))
    graph = DBLGrowingNeuralGas(max_nodes=12, epochs=12).fit(points)

    assert len(graph.positions) >= 2
    assert graph.edges
    assert all(node_id in graph.positions for edge in graph.edges for node_id in edge)
