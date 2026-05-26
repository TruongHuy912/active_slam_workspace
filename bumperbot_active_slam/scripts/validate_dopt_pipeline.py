#!/usr/bin/env python3
"""Offline end-to-end validation for the ASLAM D-opt scaffold.

Pipeline:
mini g2o lines -> parse_g2o_lines -> WeightedPoseGraph -> candidate path ->
hallucinate_graph -> spanning-tree/D-opt score.

This script intentionally does not import ROS and is not registered as a runtime
entry point.
"""

from __future__ import annotations

from pathlib import Path
import sys

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
if str(PACKAGE_ROOT) not in sys.path:
    sys.path.insert(0, str(PACKAGE_ROOT))

from bumperbot_active_slam.g2o_parser import parse_g2o_lines
from bumperbot_active_slam.hallucinated_graph import HallucinationConfig, PathPose, hallucinate_graph
from bumperbot_active_slam.weighted_pose_graph import WeightedPoseGraph


MINI_G2O = """
VERTEX_SE2 0 0 0 0
VERTEX_SE2 1 1 0 0
VERTEX_SE2 2 2 0 0
EDGE_SE2 0 1 1 0 0 100 0 0 100 0 100
EDGE_SE2 1 2 1 0 0 100 0 0 100 0 100
""".splitlines()


def build_base_graph() -> WeightedPoseGraph:
    nodes, edges = parse_g2o_lines(MINI_G2O)
    return WeightedPoseGraph.from_nodes_edges(nodes, edges)


def run_basic_pipeline() -> dict[str, float | int | str | None]:
    base_graph = build_base_graph()
    base_nodes = base_graph.get_no_nodes()
    base_edges = base_graph.get_no_edges()
    base_score = base_graph.spanning_tree_score(anchor_id=0)
    candidate_path = [
        PathPose(2.0, 0.0, 0.0),
        PathPose(2.5, 0.0, 0.0),
        PathPose(3.0, 0.0, 0.0),
        PathPose(3.5, 0.0, 0.0),
    ]
    result = hallucinate_graph(
        base_graph,
        candidate_path,
        HallucinationConfig(plan_point_distance=0.5, loop_closure_radius=1.0),
    )

    assert base_score > 0.0
    assert result.graph.get_no_nodes() > base_nodes
    assert result.graph.get_no_edges() > base_edges
    assert result.score >= 0.0
    assert base_graph.get_no_nodes() == base_nodes
    assert base_graph.get_no_edges() == base_edges

    return {
        "base_nodes": base_nodes,
        "base_edges": base_edges,
        "base_score": base_score,
        "hallucinated_nodes": result.graph.get_no_nodes(),
        "hallucinated_edges": result.graph.get_no_edges(),
        "hallucinated_score": result.score,
        "sampled_path_nodes": result.sampled_path_nodes,
        "odom_edges_added": result.odom_edges_added,
        "loop_closure_edges_added": result.loop_closure_edges_added,
        "skipped_reason": result.skipped_reason,
    }


def run_loop_closure_pipeline() -> dict[str, float | int | str | None]:
    base_graph = build_base_graph()
    candidate_path = [
        PathPose(2.0, 0.0, 0.0),
        PathPose(1.5, 0.25, 0.0),
        PathPose(1.0, 0.25, 0.0),
    ]

    def occupancy_info_callback(_pose: PathPose) -> tuple[float, float]:
        return 0.2, 0.2

    result = hallucinate_graph(
        base_graph,
        candidate_path,
        HallucinationConfig(
            plan_point_distance=0.25,
            loop_closure_radius=1.25,
            loop_closure_min_information=0.03,
            max_loop_closures_per_node=2,
        ),
        occupancy_info_callback=occupancy_info_callback,
    )
    assert result.loop_closure_edges_added > 0
    assert result.score >= 0.0
    assert base_graph.get_no_nodes() == 3
    assert base_graph.get_no_edges() == 2
    return {
        "lc_hallucinated_nodes": result.graph.get_no_nodes(),
        "lc_hallucinated_edges": result.graph.get_no_edges(),
        "lc_hallucinated_score": result.score,
        "lc_sampled_path_nodes": result.sampled_path_nodes,
        "lc_odom_edges_added": result.odom_edges_added,
        "lc_loop_closure_edges_added": result.loop_closure_edges_added,
        "lc_skipped_reason": result.skipped_reason,
    }


def print_summary(title: str, summary: dict[str, float | int | str | None]) -> None:
    print(title)
    for key, value in summary.items():
        if isinstance(value, float):
            print(f"  {key}: {value:.6f}")
        else:
            print(f"  {key}: {value}")


def main() -> None:
    basic = run_basic_pipeline()
    loop_closure = run_loop_closure_pipeline()
    print_summary("D-opt offline pipeline", basic)
    print_summary("D-opt offline pipeline with loop closure callback", loop_closure)
    print("validate_dopt_pipeline passed")


if __name__ == "__main__":
    main()
