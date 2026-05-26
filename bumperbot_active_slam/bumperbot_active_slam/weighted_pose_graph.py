"""ROS-independent weighted pose graph and D-opt helpers.

This module is a Phase 1 math scaffold ported from the ROS 1 ASLAM code:

- ``aslam_rosbot/scripts/weighted_pose_graph_class.py``
- ``aslam_rosbot/scripts/functions.py::getGraph``
- ``aslam_rosbot/scripts/controller_graphD.py`` D-opt scoring block

It intentionally has no ROS imports and is not connected to runtime goal
selection yet. Hallucinated graph construction, live SLAM graph input, and loop
closure simulation belong to later phases.
"""

from __future__ import annotations

from dataclasses import dataclass
import copy as copy_module
import math
from typing import Iterable, Mapping, Optional, Sequence


InformationInput = Sequence[float] | Sequence[Sequence[float]]


@dataclass(frozen=True)
class PoseGraphNode:
    """One SE2 pose-graph node."""

    id: int
    x: float
    y: float
    theta: float = 0.0


@dataclass(frozen=True)
class PoseGraphEdge:
    """One weighted pose-graph edge.

    ``information`` accepts either a 3x3 matrix or the six upper-triangular
    values used by g2o ``EDGE_SE2`` lines:
    ``Ixx, Ixy, Ixtheta, Iyy, Iytheta, Ithetatheta``.
    """

    from_id: int
    to_id: int
    edge_type: int
    information: InformationInput
    delta: Optional[Sequence[float]] = None


@dataclass(frozen=True)
class WeightedPoseGraphEdge:
    """Stored edge with normalized information matrix and D-opt weight."""

    from_id: int
    to_id: int
    edge_type: int
    information: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]
    weight: float
    delta: Optional[tuple[float, ...]] = None


class WeightedPoseGraph:
    """Small ROS-independent weighted graph used for ASLAM D-opt scoring."""

    def __init__(self, criteria: str = "d_opt") -> None:
        if criteria != "d_opt":
            raise ValueError("Only criteria='d_opt' is supported")
        self.criteria = criteria
        self.nodes: dict[int, PoseGraphNode] = {}
        self.edges: list[WeightedPoseGraphEdge] = []

    @classmethod
    def from_nodes_edges(
        cls,
        nodes: Iterable[PoseGraphNode | Sequence[float] | Mapping[str, float]],
        edges: Iterable[PoseGraphEdge | Sequence[float] | Mapping[str, object]],
        criteria: str = "d_opt",
    ) -> "WeightedPoseGraph":
        """Build a graph from dataclasses, dicts, or original g2o-like arrays.

        Original ROS 1 ``functions.py::getGraph`` produced nodes as
        ``[id, x, y, theta]`` and edges as
        ``[from, to, type, dx, dy, dtheta, Ixx, Ixy, Ixtheta, Iyy, Iytheta, Itt]``.
        This constructor accepts that shape directly.
        """

        graph = cls(criteria=criteria)
        for node in nodes:
            graph.add_node(*_coerce_node_args(node))
        for edge in edges:
            graph.add_edge(*_coerce_edge_args(edge))
        return graph

    def add_node(self, node_id: int, x: float, y: float, theta: float = 0.0) -> PoseGraphNode:
        node = PoseGraphNode(int(node_id), float(x), float(y), float(theta))
        self.nodes[node.id] = node
        return node

    def add_edge(
        self,
        from_id: int,
        to_id: int,
        edge_type: int,
        information: InformationInput,
        delta: Optional[Sequence[float]] = None,
    ) -> WeightedPoseGraphEdge:
        if int(from_id) not in self.nodes:
            self.add_node(int(from_id), 0.0, 0.0, 0.0)
        if int(to_id) not in self.nodes:
            self.add_node(int(to_id), 0.0, 0.0, 0.0)
        matrix = information_matrix_3x3(information)
        weight = self.edge_dopt_weight(matrix)
        edge = WeightedPoseGraphEdge(
            from_id=int(from_id),
            to_id=int(to_id),
            edge_type=int(edge_type),
            information=matrix,
            weight=weight,
            delta=tuple(float(value) for value in delta) if delta is not None else None,
        )
        self.edges.append(edge)
        return edge

    def copy(self) -> "WeightedPoseGraph":
        clone = WeightedPoseGraph(criteria=self.criteria)
        clone.nodes = copy_module.deepcopy(self.nodes)
        clone.edges = copy_module.deepcopy(self.edges)
        return clone

    @staticmethod
    def edge_dopt_weight(information: InformationInput) -> float:
        """Return the D-opt edge weight used by the original graph class.

        The ROS 1 code computes ``exp(sum(log(eigenvalues)) / 3)`` for positive
        eigenvalues of the 3x3 information matrix. For symmetric positive
        definite matrices, that equals ``exp(logdet(I) / 3)``. Bad, singular, or
        non-positive matrices return ``0.0`` as a safe fallback.
        """

        matrix = information_matrix_3x3(information)
        logdet = log_determinant_spd(matrix)
        if logdet is None:
            return 0.0
        weight = math.exp(logdet / 3.0)
        if not math.isfinite(weight) or weight <= 0.0:
            return 0.0
        return weight

    def laplacian_matrix(self) -> list[list[float]]:
        """Return weighted graph Laplacian ordered by sorted node id."""

        node_ids = self.node_ids()
        index_by_id = {node_id: index for index, node_id in enumerate(node_ids)}
        size = len(node_ids)
        laplacian = [[0.0 for _ in range(size)] for _ in range(size)]
        for edge in self.edges:
            if edge.weight <= 0.0:
                continue
            if edge.from_id not in index_by_id or edge.to_id not in index_by_id:
                continue
            u = index_by_id[edge.from_id]
            v = index_by_id[edge.to_id]
            w = edge.weight
            laplacian[u][u] += w
            laplacian[v][v] += w
            laplacian[u][v] -= w
            laplacian[v][u] -= w
        return laplacian

    def anchored_laplacian(self, anchor_id: int = 0) -> list[list[float]]:
        """Return Laplacian with deterministic anchor row/column removed."""

        node_ids = self.node_ids()
        if not node_ids:
            return []
        anchor = int(anchor_id)
        if anchor not in self.nodes:
            anchor = node_ids[0]
        anchor_index = node_ids.index(anchor)
        laplacian = self.laplacian_matrix()
        return [
            [value for col, value in enumerate(row) if col != anchor_index]
            for row_index, row in enumerate(laplacian)
            if row_index != anchor_index
        ]

    def spanning_tree_score(self, anchor_id: int = 0) -> float:
        """Compute the normalized spanning-tree / D-opt graph score.

        This mirrors ``controller_graphD.py``:
        ``n ** (1 / n) * exp(logdet(L_anchor) / n)``.
        Disconnected, empty, singular, or numerically invalid graphs return
        ``0.0`` rather than raising.
        """

        node_count = len(self.nodes)
        if node_count <= 1 or not self.edges:
            return 0.0
        logdet = log_determinant_spd(self.anchored_laplacian(anchor_id=anchor_id))
        if logdet is None:
            return 0.0
        score = (float(node_count) ** (1.0 / float(node_count))) * math.exp(logdet / float(node_count))
        if not math.isfinite(score) or score <= 0.0:
            return 0.0
        return score

    def find_neighbors(self, node_id: int, radius: float) -> list[int]:
        """Return node ids within ``radius`` of ``node_id``, sorted by distance.

        This is the ROS-independent base needed by later loop-closure work. The
        original class used scikit-learn and also ignored very recent nodes in
        one caller; that recency policy belongs in the later hallucination phase.
        """

        current = self.nodes.get(int(node_id))
        if current is None or radius < 0.0:
            return []
        found: list[tuple[float, int]] = []
        for candidate_id, candidate in self.nodes.items():
            if candidate_id == current.id:
                continue
            distance = math.hypot(candidate.x - current.x, candidate.y - current.y)
            if distance <= radius:
                found.append((distance, candidate_id))
        found.sort(key=lambda item: (item[0], item[1]))
        return [candidate_id for _distance, candidate_id in found]

    def node_ids(self) -> list[int]:
        return sorted(self.nodes)

    def get_no_nodes(self) -> int:
        return len(self.nodes)

    def get_no_edges(self) -> int:
        return len(self.edges)


def information_matrix_3x3(
    information: InformationInput,
) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    """Normalize information input to a symmetric 3x3 matrix."""

    values = list(information)
    if len(values) == 3 and all(_is_sequence(row) and len(row) == 3 for row in values):
        matrix = tuple(tuple(float(value) for value in row) for row in values)  # type: ignore[arg-type]
        return (
            (matrix[0][0], matrix[0][1], matrix[0][2]),
            (matrix[1][0], matrix[1][1], matrix[1][2]),
            (matrix[2][0], matrix[2][1], matrix[2][2]),
        )
    if len(values) == 6:
        ixx, ixy, ixt, iyy, iyt, itt = (float(value) for value in values)  # type: ignore[arg-type]
        return (
            (ixx, ixy, ixt),
            (ixy, iyy, iyt),
            (ixt, iyt, itt),
        )
    raise ValueError("information must be a 3x3 matrix or six g2o upper-triangular values")


def log_determinant_spd(matrix: Sequence[Sequence[float]]) -> Optional[float]:
    """Return log(det(matrix)) for SPD matrices using Cholesky decomposition."""

    if len(matrix) == 0:
        return None
    size = len(matrix)
    if any(len(row) != size for row in matrix):
        return None
    a = [[float(value) for value in row] for row in matrix]
    chol = [[0.0 for _ in range(size)] for _ in range(size)]
    log_diag_sum = 0.0
    for row in range(size):
        for col in range(row + 1):
            value = a[row][col] - sum(chol[row][k] * chol[col][k] for k in range(col))
            if row == col:
                if value <= 1.0e-12 or not math.isfinite(value):
                    return None
                diag = math.sqrt(value)
                chol[row][col] = diag
                log_diag_sum += math.log(diag)
            else:
                diag = chol[col][col]
                if abs(diag) <= 1.0e-12:
                    return None
                chol[row][col] = value / diag
    return 2.0 * log_diag_sum


def _coerce_node_args(node: PoseGraphNode | Sequence[float] | Mapping[str, float]) -> tuple[int, float, float, float]:
    if isinstance(node, PoseGraphNode):
        return node.id, node.x, node.y, node.theta
    if isinstance(node, Mapping):
        return int(node["id"]), float(node["x"]), float(node["y"]), float(node.get("theta", 0.0))
    values = list(node)
    if len(values) < 3:
        raise ValueError("node sequences must contain at least [id, x, y]")
    theta = float(values[3]) if len(values) > 3 else 0.0
    return int(values[0]), float(values[1]), float(values[2]), theta


def _coerce_edge_args(
    edge: PoseGraphEdge | Sequence[float] | Mapping[str, object],
) -> tuple[int, int, int, InformationInput, Optional[Sequence[float]]]:
    if isinstance(edge, PoseGraphEdge):
        return edge.from_id, edge.to_id, edge.edge_type, edge.information, edge.delta
    if isinstance(edge, Mapping):
        delta = edge.get("delta")
        return (
            int(edge["from_id"]),
            int(edge["to_id"]),
            int(edge.get("edge_type", 0)),
            edge["information"],  # type: ignore[return-value]
            delta if delta is None else list(delta),  # type: ignore[arg-type]
        )
    values = list(edge)
    if len(values) >= 12:
        return int(values[0]), int(values[1]), int(values[2]), values[6:12], values[3:6]
    if len(values) >= 9:
        return int(values[0]), int(values[1]), int(values[2]), values[3:9], None
    raise ValueError("edge sequences must contain original [from,to,type,delta3,info6] or [from,to,type,info6]")


def _is_sequence(value: object) -> bool:
    return isinstance(value, Sequence) and not isinstance(value, (str, bytes))


def _run_self_check() -> None:
    info = [2.0, 0.0, 0.0, 2.0, 0.0, 2.0]
    two_node = WeightedPoseGraph.from_nodes_edges(
        [PoseGraphNode(0, 0.0, 0.0, 0.0), PoseGraphNode(1, 1.0, 0.0, 0.0)],
        [PoseGraphEdge(0, 1, 0, info)],
    )
    assert two_node.edge_dopt_weight(info) > 0.0
    assert two_node.spanning_tree_score(anchor_id=0) > 0.0

    chain = WeightedPoseGraph.from_nodes_edges(
        [[0, 0.0, 0.0, 0.0], [1, 1.0, 0.0, 0.0], [2, 2.0, 0.0, 0.0]],
        [[0, 1, 0, 1.0, 0.0, 0.0, *info], [1, 2, 0, 1.0, 0.0, 0.0, *info]],
    )
    assert chain.get_no_nodes() == 3
    assert chain.get_no_edges() == 2
    assert chain.spanning_tree_score(anchor_id=0) > two_node.spanning_tree_score(anchor_id=0)
    assert chain.find_neighbors(1, 1.01) == [0, 2]

    disconnected = WeightedPoseGraph.from_nodes_edges(
        [[0, 0.0, 0.0], [1, 1.0, 0.0], [2, 5.0, 0.0]],
        [[0, 1, 0, *info]],
    )
    assert disconnected.spanning_tree_score(anchor_id=0) == 0.0

    singular = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    assert WeightedPoseGraph.edge_dopt_weight(singular) == 0.0
    print("weighted_pose_graph self-check passed")


if __name__ == "__main__":
    _run_self_check()
