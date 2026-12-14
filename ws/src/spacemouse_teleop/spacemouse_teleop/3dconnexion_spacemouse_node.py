import rclpy
from rclpy.node import Node

from xarm_msgs.msg import MoveVelocity

import pyspacemouse
import math


class SpaceMousePublisher(Node):

    def __init__(self):
        super().__init__("ufactory_spacemouse_publisher")

        self.get_logger().info("Initializing UFACTORY SpaceMouse...")

        # -----------------------------
        # Parameters
        # -----------------------------

        self.declare_parameter("debug_mode", True)
        self.debug_mode = (
            self.get_parameter("debug_mode").value
        )
        self.debug_counter = 0

        self.declare_parameter("operator_position_front", True)
        self.declare_parameter("device_path", "")

        self.declare_parameter("max_linear_velocity", 1.0)
        self.declare_parameter("max_angular_velocity", 1.0)

        self.declare_parameter("deadzone", 0.05)

        self._operator_position_front = (
            self.get_parameter("operator_position_front").value
        )

        self._device_path = (
            self.get_parameter("device_path").value
        )

        self.max_linear_velocity = (
            self.get_parameter("max_linear_velocity").value
        )

        self.max_angular_velocity = (
            self.get_parameter("max_angular_velocity").value
        )

        self.deadzone = (
            self.get_parameter("deadzone").value
        )

        # -----------------------------
        # ROS2 Publisher
        # -----------------------------

        self._velocity_publisher = self.create_publisher(
            MoveVelocity,
            "/ufactory/vc_set_cartesian_velocity",
            10
        )

        # -----------------------------
        # Safety
        # -----------------------------

        self.motion_enabled = False

        # -----------------------------
        # SpaceMouse
        # -----------------------------

        self._device = pyspacemouse.open(
            dof_callback=None,
            button_callbacks=[
                pyspacemouse.ButtonCallback(
                    [0], self._button_callback
                )
            ],
            device=self._device_path or None,
        )

        self._device_open_success = self._device is not None

        if not self._device_open_success:
            raise RuntimeError("Could not open SpaceMouse")

        # -----------------------------
        # Timer: 100 Hz
        # -----------------------------

        self._timer = self.create_timer(
            0.01,
            self._timer_callback
        )

        self.get_logger().info("SpaceMouse initialized successfully")

    # ---------------------------------
    # Deadzone
    # ---------------------------------

    def apply_deadzone(self, value):

        if abs(value) < self.deadzone:
            return 0.0

        return value

    # ---------------------------------
    # Publish velocity
    # ---------------------------------

    def publish_velocity(self, speeds):

        msg = MoveVelocity()

        msg.speeds = [float(v) for v in speeds]
        msg.is_sync = True
        msg.is_tool_coord = False
        msg.duration = 0.1

        if self.debug_mode:

            self.debug_counter += 1

            if self.debug_counter >= 10:

                self.debug_counter = 0

                self.get_logger().info(
                    f"SpaceMouse | "
                    f"X: {speeds[0]:+7.3f} mm/s | "
                    f"Y: {speeds[1]:+7.3f} mm/s | "
                    f"Z: {speeds[2]:+7.3f} mm/s | "
                    f"RX: {speeds[3]:+7.4f} rad/s | "
                    f"RY: {speeds[4]:+7.4f} rad/s | "
                    f"RZ: {speeds[5]:+7.4f} rad/s"
                )

        else:

            self._velocity_publisher.publish(msg)

    # ---------------------------------
    # SpaceMouse callback
    # ---------------------------------

    def _timer_callback(self):

        if not self._device_open_success:
            return

        try:
            # state = pyspacemouse.read()
            state = self._device.read()

            if state is None:
                self.publish_velocity([0.0] * 6)
                return

            self.get_logger().info(
                f"RAW SpaceMouse: "
                f"X={state.x:.3f}, "
                f"Y={state.y:.3f}, "
                f"Z={state.z:.3f}, "
                f"Roll={state.roll:.3f}, "
                f"Pitch={state.pitch:.3f}, "
                f"Yaw={state.yaw:.3f}",
                throttle_duration_sec=0.5
            )

            if state is None:
                self.publish_velocity([0.0] * 6)
                return

            # Original SpaceMouse axis mapping

            linear_x = -float(state.y)
            linear_y = float(state.x)
            linear_z = float(state.z)

            angular_x = -float(state.roll)
            angular_y = -float(state.pitch)
            angular_z = -float(state.yaw)

            if not self._operator_position_front:

                linear_x *= -1
                linear_y *= -1

                angular_x *= -1
                angular_y *= -1

            # Apply deadzone

            values = [
                linear_x,
                linear_y,
                linear_z,
                angular_x,
                angular_y,
                angular_z
            ]

            values = [
                self.apply_deadzone(v)
                for v in values
            ]

            # Deadman switch

            if not self.motion_enabled:

                self.publish_velocity([0.0] * 6)
                return

            # Scale velocities

            speeds = [
                values[0] * self.max_linear_velocity,
                values[1] * self.max_linear_velocity,
                values[2] * self.max_linear_velocity,
                values[3] * self.max_angular_velocity,
                values[4] * self.max_angular_velocity,
                values[5] * self.max_angular_velocity,
            ]

            # Limit values

            speeds = [
                max(-self.max_linear_velocity,
                    min(self.max_linear_velocity, v))
                if i < 3
                else max(-self.max_angular_velocity,
                         min(self.max_angular_velocity, v))
                for i, v in enumerate(speeds)
            ]

            if not all(math.isfinite(v) for v in speeds):
                speeds = [0.0] * 6

            self.publish_velocity(speeds)

        except Exception as e:

            self.get_logger().error(
                f"SpaceMouse error: {e}"
            )

            self.publish_velocity([0.0] * 6)

    # ---------------------------------
    # Button callback
    # ---------------------------------

    def _button_callback(
        self,
        state,
        buttons,
        pressed_buttons
    ):

        enabled = 0 in pressed_buttons

        if enabled != self.motion_enabled:

            self.motion_enabled = enabled

            if enabled:
                self.get_logger().info(
                    "Motion ENABLED"
                )

            else:
                self.get_logger().info(
                    "Motion DISABLED"
                )

                self.publish_velocity([0.0] * 6)


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = SpaceMousePublisher()

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if node is not None:

            node.publish_velocity([0.0] * 6)

            node.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":
    main()