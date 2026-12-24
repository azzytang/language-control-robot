"""Define a joint-space planning interface independently of ROS 2."""

from typing import Sequence

# Each waypoint contains elapsed seconds and six joint positions in radians.
JointTrajectory = Sequence[tuple[float, Sequence[float]]]


class TrajectoryPlanner:
    """Plan, sample, and validate timed waypoints in joint space."""

    def plan_trajectory(
        self,
        start_angles_rad: Sequence[float],
        target_angles_rad: Sequence[float],
        duration_s: float,
    ) -> JointTrajectory:
        """Plan a timed trajectory between two six-joint positions."""
        # TODO: Generate waypoints for the requested duration within motion limits.
        raise NotImplementedError

    def interpolate_trajectory(
        self, trajectory: JointTrajectory, time_s: float
    ) -> tuple[float, ...]:
        """Sample six positions in radians at an elapsed time within the trajectory."""
        # TODO: Interpolate between the waypoints surrounding time_s.
        raise NotImplementedError

    def validate_trajectory(self, trajectory: JointTrajectory) -> bool:
        """Return whether the waypoint times and joint motion satisfy configured limits."""
        # TODO: Check waypoint shape, time ordering, and joint motion bounds.
        raise NotImplementedError
