"""Nav2-safe goal search for ASLAM frontier targets.

This module keeps the ASLAM frontier target separate from the actual Nav2
navigation goal. The frontier centroid remains the target used by information
gain, entropy, and utility scoring. The navigation goal may be the centroid or a
small offset toward known free space after validation by the ROS 2 node.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from bumperbot_active_slam.entropy_utils import Cell, Point2D


CostLookup = Callable[[Point2D], tuple[Optional[int], str]]
CellLookup = Callable[[Point2D], Optional[Cell]]
GoalValidator = Callable[[Point2D, bool], Any]
ValidationReason = Callable[[], str]


@dataclass(frozen=True)
class FrontierTargetStatus:
    """Costmap classification for the original frontier centroid."""

    centroid_xy: Point2D
    centroid_cell: Optional[Cell]
    costmap_cost: Optional[int]
    usable_as_goal: bool
    keep_for_goal_search: bool
    reason: str


@dataclass(frozen=True)
class OffsetGoalAttempt:
    """One attempted actual navigation goal near a frontier target."""

    offset: float
    xy: Point2D
    cell: Optional[Cell]
    costmap_cost: Optional[int]
    accepted: bool
    reason: str


@dataclass(frozen=True)
class FrontierGoalSearchResult:
    """Result of converting one frontier target into a Nav2 goal."""

    accepted: bool
    nav_goal_xy: Optional[Point2D]
    nav_goal_cell: Optional[Cell]
    used_offset_goal: bool
    offset_used: float
    attempts: list[OffsetGoalAttempt]
    reason: str
    target_status: FrontierTargetStatus
    candidate_goal: Any = None


class FrontierGoalSearch:
    """Find a safe Nav2 goal while preserving the ASLAM frontier target."""

    def __init__(
        self,
        *,
        allow_inflated_frontier_for_goal_search: bool,
        allow_unknown_frontier_for_goal_search: bool,
        enable_offset_goal_candidates: bool,
        frontier_goal_offset_min: float,
        frontier_goal_offset_max: float,
        frontier_goal_offset_step: float,
        nav_goal_costmap_threshold: int,
    ) -> None:
        self.allow_inflated_frontier_for_goal_search = allow_inflated_frontier_for_goal_search
        self.allow_unknown_frontier_for_goal_search = allow_unknown_frontier_for_goal_search
        self.enable_offset_goal_candidates = enable_offset_goal_candidates
        self.frontier_goal_offset_min = float(frontier_goal_offset_min)
        self.frontier_goal_offset_max = float(frontier_goal_offset_max)
        self.frontier_goal_offset_step = float(frontier_goal_offset_step)
        self.nav_goal_costmap_threshold = int(nav_goal_costmap_threshold)

    def classify_frontier_target(
        self,
        centroid_xy: Point2D,
        centroid_cell: Optional[Cell],
        costmap_cost: Optional[int],
        costmap_reason: str = "",
    ) -> FrontierTargetStatus:
        """Classify the centroid as direct goal, offset-search target, or reject."""

        if centroid_cell is None:
            return FrontierTargetStatus(
                centroid_xy,
                centroid_cell,
                costmap_cost,
                usable_as_goal=False,
                keep_for_goal_search=False,
                reason="frontier_off_map",
            )
        if costmap_cost is None:
            return FrontierTargetStatus(
                centroid_xy,
                centroid_cell,
                costmap_cost,
                usable_as_goal=False,
                keep_for_goal_search=False,
                reason=costmap_reason or "costmap_outside",
            )
        if costmap_cost < 0:
            return FrontierTargetStatus(
                centroid_xy,
                centroid_cell,
                costmap_cost,
                usable_as_goal=False,
                keep_for_goal_search=self.allow_unknown_frontier_for_goal_search,
                reason="costmap_unknown",
            )
        if costmap_cost >= 100:
            return FrontierTargetStatus(
                centroid_xy,
                centroid_cell,
                costmap_cost,
                usable_as_goal=False,
                keep_for_goal_search=False,
                reason="costmap_lethal",
            )
        if costmap_cost >= self.nav_goal_costmap_threshold:
            return FrontierTargetStatus(
                centroid_xy,
                centroid_cell,
                costmap_cost,
                usable_as_goal=False,
                keep_for_goal_search=self.allow_inflated_frontier_for_goal_search,
                reason="costmap_inflated",
            )
        return FrontierTargetStatus(
            centroid_xy,
            centroid_cell,
            costmap_cost,
            usable_as_goal=True,
            keep_for_goal_search=True,
            reason="centroid_usable_as_goal",
        )

    def generate_offset_candidates(self, frontier_xy: Point2D, robot_xy: Point2D) -> list[tuple[float, Point2D]]:
        """Generate offsets from frontier centroid back toward the robot."""

        if not self.enable_offset_goal_candidates:
            return []
        if self.frontier_goal_offset_step <= 0.0 or self.frontier_goal_offset_max <= 0.0:
            return []
        dx = robot_xy[0] - frontier_xy[0]
        dy = robot_xy[1] - frontier_xy[1]
        distance = math.hypot(dx, dy)
        if distance <= 1.0e-9:
            return []
        direction = (dx / distance, dy / distance)
        offsets: list[tuple[float, Point2D]] = []
        offset = max(0.0, self.frontier_goal_offset_min)
        max_offset = max(offset, self.frontier_goal_offset_max)
        while offset <= max_offset + 1.0e-9:
            clamped = min(offset, distance)
            offsets.append((
                round(offset, 3),
                (frontier_xy[0] + clamped * direction[0], frontier_xy[1] + clamped * direction[1]),
            ))
            offset += self.frontier_goal_offset_step
        return offsets

    def search(
        self,
        *,
        frontier_xy: Point2D,
        frontier_cell: Optional[Cell],
        robot_xy: Point2D,
        centroid_cost: Optional[int],
        centroid_cost_reason: str,
        validate_goal: GoalValidator,
        cell_lookup: CellLookup,
        cost_lookup: CostLookup,
        validation_reason: ValidationReason,
    ) -> FrontierGoalSearchResult:
        """Try centroid then directional offset goals using caller validation."""

        status = self.classify_frontier_target(frontier_xy, frontier_cell, centroid_cost, centroid_cost_reason)
        attempts: list[OffsetGoalAttempt] = []
        if not status.keep_for_goal_search:
            return FrontierGoalSearchResult(False, None, None, False, 0.0, attempts, status.reason, status)

        if status.usable_as_goal:
            candidate = validate_goal(frontier_xy, False)
            if candidate is not None:
                return FrontierGoalSearchResult(
                    True,
                    getattr(candidate, "xy", frontier_xy),
                    getattr(candidate, "cell", frontier_cell),
                    False,
                    0.0,
                    attempts,
                    "centroid_goal_accepted",
                    status,
                    candidate,
                )
            attempts.append(OffsetGoalAttempt(
                0.0,
                frontier_xy,
                frontier_cell,
                centroid_cost,
                False,
                validation_reason() or "centroid_goal_rejected",
            ))

        for offset, goal_xy in self.generate_offset_candidates(frontier_xy, robot_xy):
            goal_cell = cell_lookup(goal_xy)
            goal_cost, goal_cost_reason = cost_lookup(goal_xy)
            if goal_cell is None:
                attempts.append(OffsetGoalAttempt(offset, goal_xy, None, goal_cost, False, "offset_goal_off_map"))
                continue
            candidate = validate_goal(goal_xy, True)
            if candidate is not None:
                attempts.append(OffsetGoalAttempt(offset, goal_xy, goal_cell, goal_cost, True, "accepted"))
                return FrontierGoalSearchResult(
                    True,
                    getattr(candidate, "xy", goal_xy),
                    getattr(candidate, "cell", goal_cell),
                    True,
                    offset,
                    attempts,
                    "offset_goal_accepted",
                    status,
                    candidate,
                )
            attempts.append(OffsetGoalAttempt(
                offset,
                goal_xy,
                goal_cell,
                goal_cost,
                False,
                validation_reason() or goal_cost_reason or "offset_goal_rejected",
            ))

        reason = attempts[-1].reason if attempts else status.reason
        return FrontierGoalSearchResult(False, None, None, False, 0.0, attempts, reason, status)
