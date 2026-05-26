"""ROS-independent g2o pose-graph parser for ASLAM D-opt scaffolding.

This module ports the useful part of ``aslam_rosbot/scripts/functions.py::getGraph``
into typed ROS 2 Python data structures. It does not integrate with the runtime
Active SLAM node.
"""

from __future__ import annotations

from pathlib import Path
from typing import Iterable, Sequence

try:  # Package import when installed or run via PYTHONPATH.
    from bumperbot_active_slam.weighted_pose_graph import PoseGraphEdge, PoseGraphNode, WeightedPoseGraph
except ImportError:  # Direct script execution from this directory.
    from weighted_pose_graph import PoseGraphEdge, PoseGraphNode, WeightedPoseGraph


COMMENT_PREFIXES = ("#", "%")


def parse_g2o_file(path: str | Path) -> tuple[list[PoseGraphNode], list[PoseGraphEdge]]:
    """Parse a g2o file into pose graph nodes and edges."""

    with Path(path).open("r", encoding="utf-8") as stream:
        return parse_g2o_lines(stream)


def load_weighted_pose_graph_from_g2o(path: str | Path, criteria: str = "d_opt") -> WeightedPoseGraph:
    """Parse ``path`` and return a :class:`WeightedPoseGraph`."""

    nodes, edges = parse_g2o_file(path)
    return WeightedPoseGraph.from_nodes_edges(nodes, edges, criteria=criteria)


def parse_g2o_lines(lines: Iterable[str]) -> tuple[list[PoseGraphNode], list[PoseGraphEdge]]:
    """Parse g2o lines.

    Supported records:
    - ``VERTEX_SE2 id x y theta``
    - ``EDGE_SE2 from_id to_id dx dy dtheta Ixx Ixy Ixtheta Iyy Iytheta Ithetatheta``

    Blank lines, comments, and unknown tags are ignored. Malformed supported
    records raise ``ValueError`` with the input line number.
    """

    nodes: list[PoseGraphNode] = []
    edges: list[PoseGraphEdge] = []
    for line_number, raw_line in enumerate(lines, start=1):
        line = strip_inline_comment(raw_line).strip()
        if not line:
            continue
        parts = line.split()
        tag = parts[0]
        if tag == "VERTEX_SE2":
            nodes.append(parse_vertex_se2(parts, line_number))
        elif tag == "EDGE_SE2":
            edges.append(parse_edge_se2(parts, line_number))
        else:
            continue
    return nodes, edges


def parse_vertex_se2(parts: Sequence[str], line_number: int) -> PoseGraphNode:
    if len(parts) != 5:
        raise ValueError(f"Malformed VERTEX_SE2 at line {line_number}: expected 5 fields, got {len(parts)}")
    try:
        return PoseGraphNode(
            id=int(parts[1]),
            x=float(parts[2]),
            y=float(parts[3]),
            theta=float(parts[4]),
        )
    except ValueError as exc:
        raise ValueError(f"Malformed VERTEX_SE2 at line {line_number}: {exc}") from exc


def parse_edge_se2(parts: Sequence[str], line_number: int) -> PoseGraphEdge:
    if len(parts) != 12:
        raise ValueError(f"Malformed EDGE_SE2 at line {line_number}: expected 12 fields, got {len(parts)}")
    try:
        from_id = int(parts[1])
        to_id = int(parts[2])
        delta = tuple(float(value) for value in parts[3:6])
        # g2o stores the upper-triangular information matrix as q11 q12 q13 q22 q23 q33.
        information = tuple(float(value) for value in parts[6:12])
        edge_type = 0 if abs(from_id - to_id) == 1 else 1
        return PoseGraphEdge(
            from_id=from_id,
            to_id=to_id,
            edge_type=edge_type,
            information=information,
            delta=delta,
        )
    except ValueError as exc:
        raise ValueError(f"Malformed EDGE_SE2 at line {line_number}: {exc}") from exc


def strip_inline_comment(line: str) -> str:
    """Remove simple g2o comments without touching numeric fields."""

    stripped = line.lstrip()
    if not stripped or stripped.startswith(COMMENT_PREFIXES):
        return ""
    for prefix in COMMENT_PREFIXES:
        marker = f" {prefix}"
        index = line.find(marker)
        if index >= 0:
            return line[:index]
    return line


def _run_self_check() -> None:
    mini_g2o = """
# Tiny pose graph
VERTEX_SE2 0 0 0 0
VERTEX_SE2 1 1 0 0
EDGE_SE2 0 1 1 0 0 100 0 0 100 0 100
UNKNOWN_TAG ignored safely

""".splitlines()
    nodes, edges = parse_g2o_lines(mini_g2o)
    assert len(nodes) == 2
    assert len(edges) == 1
    assert nodes[0] == PoseGraphNode(0, 0.0, 0.0, 0.0)
    assert edges[0].from_id == 0
    assert edges[0].to_id == 1
    assert tuple(edges[0].delta or ()) == (1.0, 0.0, 0.0)
    assert tuple(edges[0].information) == (100.0, 0.0, 0.0, 100.0, 0.0, 100.0)
    graph = WeightedPoseGraph.from_nodes_edges(nodes, edges)
    assert graph.spanning_tree_score(anchor_id=0) > 0.0

    try:
        parse_g2o_lines(["VERTEX_SE2 1 0 0"])
    except ValueError as exc:
        assert "line 1" in str(exc)
    else:
        raise AssertionError("malformed VERTEX_SE2 did not raise")
    print("g2o_parser self-check passed")


if __name__ == "__main__":
    _run_self_check()
