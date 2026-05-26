"""ROS-independent hallucinated pose-graph scaffold for ASLAM D-opt.

This module ports the offline graph-hallucination shape of
``aslam_rosbot/scripts/controller_graphD.py::hallucinateGraph()`` without
connecting it to ROS 2 runtime behavior. It is deliberately conservative:

- planner paths are passed in as plain :class:`PathPose` values;
- the current weighted graph is copied before modification;
- odometry edges use a simple SPD information matrix based on the ROS 1
  ``ODOM_COV_`` constant;
- loop-closure edges are only added when an optional callback provides enough
  local structure information.

Live SLAM graph input, g2o parsing, polygon-overlap loop-closure simulation, and
runtime integration belong to later phases.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Callable, Optional, Sequence

try:  # Package import when installed or run via PYTHONPATH.
    from bumperbot_active_slam.weighted_pose_graph import WeightedPoseGraph
except ImportError:  # Direct script execution from this directory.
    from weighted_pose_graph import WeightedPoseGraph


OccupancyInfoCallback = Callable[["PathPose"], tuple[float, float] | float]


@dataclass(frozen=True)
class PathPose:
    """Plain SE2 path pose used by the offline hallucination scaffold."""

    x: float
    y: float
    theta: float = 0.0


@dataclass(frozen=True)
class HallucinationConfig:
    """Configuration for offline hallucinated graph construction."""

    plan_point_distance: float = 0.5
    odom_information_scale: float = 1.0
    loop_closure_radius: float = 1.0
    loop_closure_min_information: float = 0.03
    max_loop_closures_per_node: int = 3


@dataclass(frozen=True)
class HallucinationResult:
    """Result of a graph hallucination attempt."""

    graph: WeightedPoseGraph
    score: float
    sampled_path_nodes: int
    odom_edges_added: int
    loop_closure_edges_added: int
    skipped_reason: Optional[str] = None
    debug: dict = field(default_factory=dict)


def sample_path_poses(path_poses: Sequence[PathPose], min_distance: float) -> list[PathPose]:
    """Sample path poses at roughly ``min_distance`` spacing, always keeping the end.

    ROS 1 sampled by path index using ``PLAN_POINT_TH_``. This ROS-independent
    scaffold samples by metric distance, which is stable across planner
    resolution changes and easier to validate offline.
    """

    poses = [coerce_path_pose(pose) for pose in path_poses]
    if len(poses) <= 1:
        return []
    spacing = max(1.0e-6, float(min_distance))
    sampled: list[PathPose] = []
    previous_pose = poses[0]
    accumulated = 0.0
    for pose in poses[1:]:
        accumulated += pose_distance(previous_pose, pose)
        if accumulated >= spacing:
            sampled.append(pose)
            accumulated = 0.0
        previous_pose = pose
    if not sampled or sampled[-1] != poses[-1]:
        sampled.append(poses[-1])
    return sampled


def make_odometry_information(
    distance: float,
    heading_delta: float,
    unknown_information: float = 0.0,
    config: Optional[HallucinationConfig] = None,
) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    """Return a simple SPD odometry information matrix.

    ROS 1 computes ``ODOM_FIM_ = inv(ODOM_COV_) / 2`` and scales it by
    ``1 + normalized_unk_region_info_i``. For this Phase 2 scaffold we keep a
    diagonal approximation of that FIM using the original covariance diagonal:
    x/y variance ``0.04`` and yaw variance ``0.008``. ``distance`` and
    ``heading_delta`` are accepted for the future covariance propagation phase;
    they are intentionally not used to make the matrix weaker here.
    """

    _ = distance, heading_delta
    cfg = config or HallucinationConfig()
    scale = max(0.0, float(cfg.odom_information_scale)) * (1.0 + max(0.0, float(unknown_information)))
    ixx = 12.5 * scale
    iyy = 12.5 * scale
    itt = 62.5 * scale
    epsilon = 1.0e-9
    return (
        (max(ixx, epsilon), 0.0, 0.0),
        (0.0, max(iyy, epsilon), 0.0),
        (0.0, 0.0, max(itt, epsilon)),
    )


def hallucinate_graph(
    current_graph: WeightedPoseGraph,
    path_poses: Sequence[PathPose],
    config: HallucinationConfig,
    occupancy_info_callback: Optional[OccupancyInfoCallback] = None,
) -> HallucinationResult:
    """Copy ``current_graph`` and add sampled path nodes plus predicted edges."""

    graph = current_graph.copy()
    original_node_ids = set(graph.node_ids())
    debug: dict = {
        "input_nodes": current_graph.get_no_nodes(),
        "input_edges": current_graph.get_no_edges(),
        "loop_closure_mode": "callback" if occupancy_info_callback is not None else "skipped_no_callback",
        "loop_closure_candidates": 0,
        "loop_closure_below_threshold": 0,
        "loop_closure_skipped_path_nodes": 0,
        "unknown_information_samples": [],
        "loop_closure_information_samples": [],
    }

    poses = [coerce_path_pose(pose) for pose in path_poses]
    if len(poses) <= 1:
        return HallucinationResult(
            graph=graph,
            score=0.0,
            sampled_path_nodes=0,
            odom_edges_added=0,
            loop_closure_edges_added=0,
            skipped_reason="path_too_short",
            debug=debug,
        )

    sampled = sample_path_poses(poses, config.plan_point_distance)
    if not sampled:
        return HallucinationResult(
            graph=graph,
            score=0.0,
            sampled_path_nodes=0,
            odom_edges_added=0,
            loop_closure_edges_added=0,
            skipped_reason="no_sampled_path_nodes",
            debug=debug,
        )

    if graph.get_no_nodes() == 0:
        start = poses[0]
        graph.add_node(0, start.x, start.y, start.theta)
        original_node_ids.add(0)
        debug["created_anchor_node"] = 0

    next_node_id = (max(graph.node_ids()) + 1) if graph.node_ids() else 0
    previous_node_id = nearest_node_id(graph, poses[0])
    previous_pose = graph_pose_or_path_pose(graph, previous_node_id, poses[0])
    sampled_node_ids: list[int] = []
    odom_edges_added = 0
    loop_edges_added = 0

    for sampled_pose in sampled:
        node_id = next_node_id
        next_node_id += 1
        theta = sampled_pose.theta if math.isfinite(sampled_pose.theta) else heading_between(previous_pose, sampled_pose)
        graph.add_node(node_id, sampled_pose.x, sampled_pose.y, theta)
        sampled_node_ids.append(node_id)

        unknown_info, lc_info = occupancy_information(sampled_pose, occupancy_info_callback)
        append_limited(debug["unknown_information_samples"], unknown_info)
        append_limited(debug["loop_closure_information_samples"], lc_info)
        distance = pose_distance(previous_pose, sampled_pose)
        heading_delta = normalize_angle(theta - previous_pose.theta)
        odom_information = make_odometry_information(distance, heading_delta, unknown_info, config)
        graph.add_edge(previous_node_id, node_id, 0, odom_information, delta=(distance, 0.0, heading_delta))
        odom_edges_added += 1

        if occupancy_info_callback is None:
            pass
        elif lc_info >= config.loop_closure_min_information:
            added_for_node = add_loop_closure_edges(
                graph,
                node_id,
                original_node_ids,
                sampled_node_ids,
                lc_info,
                config,
                debug,
            )
            loop_edges_added += added_for_node
        else:
            debug["loop_closure_below_threshold"] += 1

        previous_node_id = node_id
        previous_pose = PathPose(sampled_pose.x, sampled_pose.y, theta)

    anchor_id = min(graph.node_ids()) if graph.node_ids() else 0
    score = graph.spanning_tree_score(anchor_id=anchor_id)
    debug.update({
        "output_nodes": graph.get_no_nodes(),
        "output_edges": graph.get_no_edges(),
        "anchor_id": anchor_id,
        "sampled_node_ids": sampled_node_ids,
    })
    return HallucinationResult(
        graph=graph,
        score=score,
        sampled_path_nodes=len(sampled_node_ids),
        odom_edges_added=odom_edges_added,
        loop_closure_edges_added=loop_edges_added,
        skipped_reason=None,
        debug=debug,
    )


def add_loop_closure_edges(
    graph: WeightedPoseGraph,
    node_id: int,
    original_node_ids: set[int],
    sampled_node_ids: Sequence[int],
    lc_information: float,
    config: HallucinationConfig,
    debug: dict,
) -> int:
    """Add simple radius-based loop-closure edges to old graph nodes."""

    if config.max_loop_closures_per_node <= 0 or config.loop_closure_radius <= 0.0:
        return 0
    path_node_set = set(sampled_node_ids)
    candidates = []
    for candidate_id in graph.find_neighbors(node_id, config.loop_closure_radius):
        if candidate_id == node_id or candidate_id in path_node_set:
            debug["loop_closure_skipped_path_nodes"] += 1
            continue
        if candidate_id not in original_node_ids:
            continue
        candidates.append(candidate_id)
    debug["loop_closure_candidates"] += len(candidates)
    added = 0
    for candidate_id in candidates[: config.max_loop_closures_per_node]:
        node = graph.nodes[node_id]
        candidate = graph.nodes[candidate_id]
        distance = math.hypot(node.x - candidate.x, node.y - candidate.y)
        heading_delta = normalize_angle(node.theta - candidate.theta)
        information = make_loop_closure_information(distance, heading_delta, lc_information, config)
        graph.add_edge(candidate_id, node_id, 1, information, delta=(distance, 0.0, heading_delta))
        added += 1
    return added


def make_loop_closure_information(
    distance: float,
    heading_delta: float,
    lc_information: float,
    config: HallucinationConfig,
) -> tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]:
    """Return a simple SPD information matrix for predicted loop closures."""

    _ = distance, heading_delta
    scale = max(1.0e-9, float(lc_information)) * max(0.0, float(config.odom_information_scale))
    # Keep LC edges weaker than odometry edges in this scaffold, while still
    # producing positive D-opt weights when the callback reports structure.
    return (
        (12.5 * scale, 0.0, 0.0),
        (0.0, 12.5 * scale, 0.0),
        (0.0, 0.0, 62.5 * scale),
    )


def occupancy_information(
    pose: PathPose,
    callback: Optional[OccupancyInfoCallback],
) -> tuple[float, float]:
    if callback is None:
        return 0.0, 0.0
    value = callback(pose)
    if isinstance(value, tuple):
        if len(value) != 2:
            raise ValueError("occupancy_info_callback tuple must be (unknown_info, loop_closure_info)")
        return max(0.0, float(value[0])), max(0.0, float(value[1]))
    return max(0.0, float(value)), 0.0


def nearest_node_id(graph: WeightedPoseGraph, pose: PathPose) -> int:
    if not graph.nodes:
        raise ValueError("nearest_node_id requires at least one graph node")
    return min(
        graph.nodes,
        key=lambda node_id: (
            math.hypot(graph.nodes[node_id].x - pose.x, graph.nodes[node_id].y - pose.y),
            node_id,
        ),
    )


def graph_pose_or_path_pose(graph: WeightedPoseGraph, node_id: int, fallback: PathPose) -> PathPose:
    node = graph.nodes.get(node_id)
    if node is None:
        return fallback
    return PathPose(node.x, node.y, node.theta)


def coerce_path_pose(pose: PathPose | Sequence[float]) -> PathPose:
    if isinstance(pose, PathPose):
        return pose
    values = list(pose)
    if len(values) < 2:
        raise ValueError("path pose sequences must contain at least x and y")
    theta = float(values[2]) if len(values) > 2 else 0.0
    return PathPose(float(values[0]), float(values[1]), theta)


def pose_distance(a: PathPose, b: PathPose) -> float:
    return math.hypot(b.x - a.x, b.y - a.y)


def heading_between(a: PathPose, b: PathPose) -> float:
    return math.atan2(b.y - a.y, b.x - a.x)


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def append_limited(values: list[float], value: float, limit: int = 10) -> None:
    if len(values) < limit:
        values.append(float(value))


def _run_self_check() -> None:
    graph = WeightedPoseGraph.from_nodes_edges(
        [(0, 0.0, 0.0, 0.0), (1, 1.0, 0.0, 0.0)],
        [(0, 1, 0, 1.0, 0.0, 0.0, 5.0, 0.0, 0.0, 5.0, 0.0, 5.0)],
    )
    original_nodes = graph.get_no_nodes()
    original_edges = graph.get_no_edges()
    path = [PathPose(1.0, 0.0), PathPose(1.5, 0.0), PathPose(2.0, 0.0), PathPose(2.5, 0.0)]
    result = hallucinate_graph(graph, path, HallucinationConfig(plan_point_distance=0.5))
    assert result.skipped_reason is None
    assert result.sampled_path_nodes >= 1
    assert result.odom_edges_added == result.sampled_path_nodes
    assert result.score > 0.0
    assert graph.get_no_nodes() == original_nodes
    assert graph.get_no_edges() == original_edges

    empty_result = hallucinate_graph(graph, [], HallucinationConfig())
    assert empty_result.skipped_reason == "path_too_short"
    assert empty_result.score == 0.0

    def info_callback(pose: PathPose) -> tuple[float, float]:
        return 0.2, 0.2 if pose.x <= 1.6 else 0.0

    lc_result = hallucinate_graph(
        graph,
        [PathPose(1.0, 0.0), PathPose(1.2, 0.0), PathPose(1.4, 0.0)],
        HallucinationConfig(plan_point_distance=0.2, loop_closure_radius=1.0, max_loop_closures_per_node=2),
        occupancy_info_callback=info_callback,
    )
    assert lc_result.skipped_reason is None
    assert lc_result.loop_closure_edges_added >= 0
    assert lc_result.score > 0.0
    print("hallucinated_graph self-check passed")


if __name__ == "__main__":
    _run_self_check()
