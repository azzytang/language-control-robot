"""Define the arm kinematics interface for planning and control."""

from typing import Sequence


class Kinematics:
    """Work with six joint angles in radians and poses in the robot base frame."""

    def forward_kinematics(
        self, joint_angles_rad: Sequence[float]
    ) -> tuple[float, float, float, float, float, float]:
        """Return x, y, z in meters and roll, pitch, yaw in radians."""
        # TODO: Compute the end-effector pose using the six-joint robot model.
        raise NotImplementedError

    def inverse_kinematics(
        self,
        target_pose: Sequence[float],
        seed_joint_angles_rad: Sequence[float] | None = None,
    ) -> tuple[float, ...] | None:
        """Find six joint angles for an x, y, z, roll, pitch, yaw target, if reachable."""
        # TODO: Solve the pose in meters and radians using the optional joint seed.
        raise NotImplementedError

    def compute_jacobian(
        self, joint_angles_rad: Sequence[float]
    ) -> tuple[tuple[float, ...], ...]:
        """Return the 6 by 6 Jacobian from joint rates to base-frame tool velocity."""
        # TODO: Compute the linear and angular velocity rows from the robot model.
        raise NotImplementedError
