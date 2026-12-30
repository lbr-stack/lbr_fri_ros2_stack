import rclpy
from geometry_msgs.msg import Transform
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint


class CartesianTrajectoryClient(Node):
    def __init__(
        self,
        node_name: str,
        base_frame: str = "lbr_link_0",
        tip_frame: str = "lbr_link_ee",
    ) -> None:
        super().__init__(node_name=node_name)
        self._base_frame = base_frame
        self._tip_frame = tip_frame
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._cartesian_reference_pub = self.create_publisher(
            MultiDOFJointTrajectory,
            "cartesian_trajectory_controller/cartesian_reference",
            1,
        )
        while self._cartesian_reference_pub.get_subscription_count() == 0:
            self.get_logger().info("Waiting for cartesian_trajectory_controller...")
            rclpy.spin_once(self, timeout_sec=1.0)
        self.get_logger().info("cartesian_trajectory_controller available.")

    def current_pose(self) -> Transform:
        while not self._tf_buffer.can_transform(
            self._base_frame, self._tip_frame, Time()
        ):
            self.get_logger().info(
                f"Waiting for transform {self._base_frame} -> {self._tip_frame}..."
            )
            rclpy.spin_once(self, timeout_sec=1.0)
        return self._tf_buffer.lookup_transform(
            self._base_frame, self._tip_frame, Time()
        ).transform

    def execute(self, pose: Transform, sec_from_start: float = 2.0) -> None:
        # a single pose per message, so that the controller interpolates a straight
        # line from the current pose, a spline through several poses would round corners
        point = MultiDOFJointTrajectoryPoint()
        point.transforms.append(pose)
        point.time_from_start = Duration(seconds=sec_from_start).to_msg()
        trajectory = MultiDOFJointTrajectory()
        trajectory.header.frame_id = self._base_frame
        trajectory.points.append(point)
        self._cartesian_reference_pub.publish(trajectory)

        # the controller has no action interface, wait for the motion to finish
        end = self.get_clock().now() + Duration(seconds=sec_from_start + 0.5)
        while self.get_clock().now() < end:
            rclpy.spin_once(self, timeout_sec=0.1)


def offset(pose: Transform, dy: float, dz: float) -> Transform:
    shifted = Transform()
    shifted.translation.x = pose.translation.x
    shifted.translation.y = pose.translation.y + dy
    shifted.translation.z = pose.translation.z + dz
    shifted.rotation = pose.rotation
    return shifted


def main(args: list = None) -> None:
    rclpy.init(args=args)
    cartesian_trajectory_client = CartesianTrajectoryClient(
        "cartesian_trajectory_client"
    )
    start = cartesian_trajectory_client.current_pose()

    # move the end-effector along a square in the y-z plane, keeping its orientation
    cartesian_trajectory_client.get_logger().info("Moving along a square.")
    side = 0.1
    for pose in [
        offset(start, side, 0.0),
        offset(start, side, side),
        offset(start, 0.0, side),
        start,
    ]:
        cartesian_trajectory_client.execute(pose)

    rclpy.shutdown()
