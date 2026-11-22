"""Small, deterministic batch Growing Neural Gas implementation.

The class deliberately has no ROS dependency so its topology can be tested
with recorded/synthetic point clouds.  A graph is fit independently for each
semantic class; joining classes would create edges between unrelated objects.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, Tuple

import numpy as np


Edge = frozenset[int]


@dataclass(frozen=True)
class Graph:
    positions: Dict[int, np.ndarray]
    edges: Dict[Edge, int]


class DBLGrowingNeuralGas:
    """Batch/epoch variant of Growing Neural Gas for a bounded 3-D cloud."""

    def __init__(self, max_nodes: int = 48, epochs: int = 40,
                 winner_rate: float = 0.12, neighbor_rate: float = 0.01,
                 max_edge_age: int = 12, insert_every: int = 4,
                 seed: int = 7, insert_count: int = 1) -> None:
        self.max_nodes = max_nodes
        self.epochs = epochs
        self.winner_rate = winner_rate
        self.neighbor_rate = neighbor_rate
        self.max_edge_age = max_edge_age
        self.insert_every = insert_every
        # Node baru per langkah penyisipan: >1 agar graf rapat (ratusan node) tidak butuh ribuan epoch.
        self.insert_count = max(1, int(insert_count))
        self.seed = seed

    def fit(self, points: np.ndarray) -> Graph:
        points = np.asarray(points, dtype=np.float64)
        points = points[np.isfinite(points).all(axis=1)]
        if len(points) < 2:
            return Graph({}, {})

        rng = np.random.default_rng(self.seed)
        initial = rng.choice(len(points), 2, replace=False)
        positions = {0: points[initial[0]].copy(), 1: points[initial[1]].copy()}
        errors = {0: 0.0, 1: 0.0}
        edges: Dict[Edge, int] = {frozenset((0, 1)): 0}
        next_id = 2

        for epoch in range(self.epochs):
            ids = np.array(sorted(positions), dtype=int)
            centers = np.stack([positions[node_id] for node_id in ids])
            d2 = ((points[:, None, :] - centers[None, :, :]) ** 2).sum(axis=2)
            nearest2 = np.argpartition(d2, kth=1, axis=1)[:, :2]
            nearest2 = np.take_along_axis(
                nearest2,
                np.argsort(np.take_along_axis(d2, nearest2, axis=1), axis=1),
                axis=1,
            )
            winners, seconds = nearest2[:, 0], nearest2[:, 1]

            sums = np.zeros_like(centers)
            counts = np.zeros(len(ids), dtype=np.int64)
            np.add.at(sums, winners, points)
            np.add.at(counts, winners, 1)
            for index, node_id in enumerate(ids):
                if counts[index]:
                    mean = sums[index] / counts[index]
                    positions[int(node_id)] += self.winner_rate * (mean - positions[int(node_id)])
                    errors[int(node_id)] += float(d2[winners == index, index].sum())

            neighbours = {node_id: set() for node_id in positions}
            for edge in edges:
                first, second = tuple(edge)
                neighbours[first].add(second)
                neighbours[second].add(first)
            for node_id, adjacent in neighbours.items():
                if not adjacent:
                    continue
                centre_index = int(np.where(ids == node_id)[0][0])
                if not counts[centre_index]:
                    continue
                mean = sums[centre_index] / counts[centre_index]
                for neighbour in adjacent:
                    positions[neighbour] += self.neighbor_rate * (mean - positions[neighbour])

            edges = {edge: age + 1 for edge, age in edges.items()}
            for first, second in np.unique(np.sort(np.column_stack((winners, seconds))), axis=0):
                if first != second:
                    edges[frozenset((int(ids[first]), int(ids[second])))] = 0
            edges = {edge: age for edge, age in edges.items() if age <= self.max_edge_age}

            connected = set().union(*edges) if edges else set()
            for node_id in list(positions):
                if node_id not in connected and len(positions) > 2:
                    positions.pop(node_id)
                    errors.pop(node_id, None)

            for _ in range(self.insert_count if (epoch + 1) % self.insert_every == 0 else 0):
                if len(positions) >= self.max_nodes or not edges:
                    break
                q = max(positions, key=lambda node_id: errors.get(node_id, 0.0))
                q_neighbours = [next(iter(edge - {q})) for edge in edges if q in edge]
                if not q_neighbours:
                    break
                f = max(q_neighbours, key=lambda node_id: errors.get(node_id, 0.0))
                positions[next_id] = 0.5 * (positions[q] + positions[f])
                edges.pop(frozenset((q, f)), None)
                edges[frozenset((q, next_id))] = 0
                edges[frozenset((next_id, f))] = 0
                errors[q] *= 0.5
                errors[f] *= 0.5
                errors[next_id] = errors[q]
                next_id += 1
            for node_id in errors:
                errors[node_id] *= 0.995

        return Graph(positions, edges)


BRIDGE = -1  # umur edge penanda "jembatan" antar potongan graf satu tanaman (bukan edge GNG asli)


def connect_components(graph: Graph) -> Tuple[Graph, int]:
    """Sambungkan semua potongan graf SATU tanaman dengan edge terpendek antar potongan (Kruskal).

    GNG hanya membuat edge di tempat yang ada titik; celah antar daun (batang tipis yang tidak
    tersegmentasi) membuat graf satu tanaman terpecah.  Jembatan diberi umur BRIDGE agar metrik
    jarak antar node bisa memakai edge GNG asli saja.  Graf antar tanaman tidak pernah digabung
    karena graf dibangun per tanaman.  Kembali (graf, jumlah potongan sebelum disambung).
    """
    ids = sorted(graph.positions)
    parent = {n: n for n in ids}

    def find(n):
        while parent[n] != n:
            parent[n] = parent[parent[n]]
            n = parent[n]
        return n

    for edge in graph.edges:
        a, b = tuple(edge)
        parent[find(a)] = find(b)
    pieces = len({find(n) for n in ids})
    if pieces <= 1:
        return graph, pieces
    xyz = np.stack([graph.positions[n] for n in ids])
    dist = np.linalg.norm(xyz[:, None, :] - xyz[None, :, :], axis=2)
    i, j = np.triu_indices(len(ids), k=1)
    edges = dict(graph.edges)
    for k in np.argsort(dist[i, j]):
        a, b = ids[i[k]], ids[j[k]]
        if find(a) != find(b):
            parent[find(a)] = find(b)
            edges[frozenset((a, b))] = BRIDGE
            if len({find(n) for n in ids}) == 1:
                break
    return Graph(graph.positions, edges), pieces


def fit_dense(points: np.ndarray, voxels_per_node: float = 10.0, min_nodes: int = 8,
              max_nodes: int = 300, max_points: int = 6000) -> Tuple[Graph, int]:
    """DBL-GNG rapat untuk awan titik daun (voxel 1 cm) satu tanaman/frame.

    Target node sebanding jumlah voxel daun (default 1 node per 10 voxel ~ satu node tiap ±3 cm
    permukaan daun), dijepit [min_nodes, max_nodes].  Karena penyisipan node terjadwal, jumlah
    epoch dihitung agar target tercapai (+30 epoch konvergensi); beberapa node disisipkan per
    langkah supaya graf ratusan node tetap cepat.  Kembali (graf, target node).
    """
    points = np.asarray(points, dtype=np.float64)
    target = int(np.clip(round(len(points) / voxels_per_node), min_nodes, max_nodes))
    sample = points if len(points) <= max_points else \
        points[np.linspace(0, len(points) - 1, max_points, dtype=int)]
    insert_count = max(1, int(np.ceil(target / 100)))
    epochs = int(np.ceil(max(target - 2, 0) / insert_count)) * 2 + 30
    gng = DBLGrowingNeuralGas(max_nodes=target, epochs=epochs, insert_every=2, insert_count=insert_count)
    return gng.fit(sample), target
