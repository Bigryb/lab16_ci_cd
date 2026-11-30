import csv
import json
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


TARGET_DISTANCE = 2.0
MAX_SPEED = 0.20
TOLERANCE = 0.10

ARTIFACTS = Path("artifacts")


class RobotController(Node):

    def __init__(self):
        super().__init__("sitl_test_node")

        self.publisher = self.create_publisher(
            Twist, "/cmd_vel", 10
        )

        self.subscription = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            10
        )

        self.position = None
        self.velocity = 0.0
        self.last_odom = 0.0
        self.sim_time = 0.0

    def odom_callback(self, msg):
        self.position = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y
        )

        self.velocity = msg.twist.twist.linear.x

        self.sim_time = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        self.last_odom = time.monotonic()

    def move(self, speed):
        command = Twist()
        command.linear.x = speed
        command.angular.z = 0.0

        self.publisher.publish(command)


def test_robot_moves_two_meters():

    ARTIFACTS.mkdir(exist_ok=True)

    result = {
        "robot": "TurtleBot3 Burger",
        "target_distance_m": TARGET_DISTANCE,
        "tolerance_m": TOLERANCE,
        "status": "FAILED"
    }

    rclpy.init()
    robot = RobotController()

    try:
        print("Waiting for Gazebo and odometry...")

        ready_deadline = time.monotonic() + 120

        while (
            robot.position is None
            or robot.publisher.get_subscription_count() == 0
        ):
            rclpy.spin_once(robot, timeout_sec=0.1)

            assert time.monotonic() < ready_deadline, (
                "Gazebo or ROS bridge is not ready"
            )

        print("Simulation is ready")

        start_x, start_y = robot.position
        start_sim = robot.sim_time
        start_wall = time.monotonic()

        result["start_x_m"] = start_x
        result["start_y_m"] = start_y

        print(
            f"Start position: "
            f"x={start_x:.3f}, y={start_y:.3f}"
        )

        print("Target: move forward 2.0 meters")

        with open(
            ARTIFACTS / "trajectory.csv",
            "w",
            newline=""
        ) as file:

            writer = csv.writer(file)

            writer.writerow([
                "time_s",
                "x_m",
                "y_m",
                "distance_m"
            ])

            last_print = -1.0

            while True:

                rclpy.spin_once(
                    robot, timeout_sec=0.1
                )

                x, y = robot.position

                distance = x - start_x
                elapsed = time.monotonic() - start_wall

                assert (
                    time.monotonic() - robot.last_odom < 5
                ), "Odometry data stopped"

                result["actual_distance_m"] = distance
                result["elapsed_wall_s"] = elapsed

                writer.writerow([
                    round(robot.sim_time - start_sim, 3),
                    round(x, 4),
                    round(y, 4),
                    round(distance, 4)
                ])

                if elapsed - last_print >= 1:
                    print(
                        f"Distance: {distance:.3f} m"
                    )
                    last_print = elapsed

                if distance >= TARGET_DISTANCE - 0.02:
                    break

                assert elapsed < 120, (
                    "Robot did not reach the target"
                )

                remaining = TARGET_DISTANCE - distance

                speed = min(
                    MAX_SPEED,
                    max(0.05, remaining)
                )

                robot.move(speed)

            print("Stopping robot...")

            stop_deadline = time.monotonic() + 15
            stop_sim = robot.sim_time

            while time.monotonic() < stop_deadline:
                robot.move(0.0)

                rclpy.spin_once(
                    robot, timeout_sec=0.1
                )

                if (
                    robot.sim_time - stop_sim >= 1.0
                    and abs(robot.velocity) < 0.01
                ):
                    break
            assert robot.sim_time - stop_sim >= 1.0, (
                "Simulation stopped updating"
            )

            assert time.monotonic() - robot.last_odom < 5, (
                "Odometry data stopped"
            )
            end_x, end_y = robot.position

            writer.writerow([
                round(robot.sim_time - start_sim, 3),
                round(end_x, 4),
                round(end_y, 4),
                round(end_x - start_x, 4)
            ])

        actual_distance = end_x - start_x
        lateral_error = abs(end_y - start_y)

        error = abs(
            TARGET_DISTANCE - actual_distance
        )

        result.update({
            "end_x_m": end_x,
            "end_y_m": end_y,
            "actual_distance_m": actual_distance,
            "error_m": error,
            "lateral_error_m": lateral_error,
            "elapsed_sim_s": robot.sim_time - start_sim,
            "elapsed_wall_s": time.monotonic() - start_wall
        })

        print(
            f"Actual distance: "
            f"{actual_distance:.3f} m"
        )

        print(f"Position error: {error:.3f} m")
        print(f"Lateral error: {lateral_error:.3f} m")

        assert error <= TOLERANCE, (
            "Target distance was not reached"
        )

        assert lateral_error <= TOLERANCE, (
            "Robot deviated from the straight path"
        )

        assert abs(robot.velocity) < 0.01, (
            "Robot did not stop"
        )

        result["status"] = "PASSED"

        print("TEST PASSED")

    except Exception as exc:
        result["failure_reason"] = str(exc)
        raise

    finally:
        robot.move(0.0)

        with open(
            ARTIFACTS / "result.json",
            "w"
        ) as file:
            json.dump(
                result,
                file,
                indent=4
            )

        robot.destroy_node()
        rclpy.shutdown()
