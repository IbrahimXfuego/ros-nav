"""Greedy selection of distinct frontier regions across the team."""

from collections.abc import Iterable
from dataclasses import dataclass
from math import dist

Point = tuple[float, float]


@dataclass(frozen=True)
class Candidate:
    robot: str
    region: Point
    goal: Point
    local_goal: Point
    yaw: float
    cost: int
    size: int

    @property
    def score(self) -> float:
        return self.size / (1 + self.cost)


def allocate(
    candidates: Iterable[Candidate],
    active: Iterable[Candidate] = (),
    *,
    separation: float = 0.75,
) -> tuple[Candidate, ...]:
    """Reserve a region and goal for at most one robot per planning cycle."""
    reserved = list(active)
    assigned_robots = {candidate.robot for candidate in reserved}
    picked = []
    for candidate in sorted(candidates, key=lambda item: (-item.score, item.cost, item.robot, item.goal)):
        if candidate.robot in assigned_robots:
            continue
        if any(dist(candidate.region, other.region) < separation
               or dist(candidate.goal, other.goal) < separation for other in reserved):
            continue
        picked.append(candidate)
        reserved.append(candidate)
        assigned_robots.add(candidate.robot)
    return tuple(picked)
