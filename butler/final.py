import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from std_msgs.msg import String
import math
import time
import argparse


class ButlerRobot(Node):
    def __init__(self, scenario: int):
        super().__init__('butler_robot')
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # Fixed map locations
        self.locations = {
            'home': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'kitchen': {'x': 10.35, 'y': 0.20, 'yaw': 0.0},
            'table1': {'x': 11.25, 'y': 3.88, 'yaw': 0.0},
            'table2': {'x': 6.25, 'y': 3.77, 'yaw': 0.0},
            'table3': {'x': 2.19, 'y': 4.11, 'yaw': 0.0},
        }

        # Orders list
        self.orders = []
        self.scenario = scenario
        self._current_goal_handle = None
        self._current_state = "idle"
        self.any_order_canceled = False

        # Subscribers for cancel / confirm (for scenario 4/6/7)
        self.cancel_sub = self.create_subscription(String, '/butler/cancel', self.cancel_callback, 10)
        self.confirm_sub = self.create_subscription(String, '/butler/confirm', self.confirm_callback, 10)

        # Last confirmation received
        self.last_confirm = None

    # ----------------- Core navigation -----------------
    def send_goal(self, location, state_name="moving"):
        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = location['x']
        pose.pose.position.y = location['y']
        yaw = location['yaw']
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal_msg.pose = pose

        self._current_state = state_name
        self.action_client.wait_for_server()
        future = self.action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, future)
        self._current_goal_handle = future.result()
        if not self._current_goal_handle.accepted:
            self.get_logger().warn("Goal rejected")
            return False

        result_future = self._current_goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        return True

    def cancel_callback(self, msg):
        if self._current_goal_handle:
            self.get_logger().warn(f"Received cancel: {msg.data}, canceling current goal...")
            cancel_future = self._current_goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future)
            if self._current_state == "going_to_table":
                self.return_to_kitchen()
                self.return_home()
            elif self._current_state == "going_to_kitchen":
                self.return_home()

    def confirm_callback(self, msg):
        self.last_confirm = msg.data.strip().lower()
        self.get_logger().info(f"Confirmation received: {self.last_confirm}")

    # ----------------- Helpers -----------------
    def wait_for_confirmation(self, prompt, timeout):
        self.get_logger().info(prompt)
        start_time = time.time()
        while time.time() - start_time < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_confirm is not None:
                if "yes" in self.last_confirm:
                    self.last_confirm = None
                    return True
                elif "cancel" in self.last_confirm:
                    self.last_confirm = None
                    return False
        return False

    def return_to_kitchen(self):
        self.get_logger().info("Returning to kitchen...")
        self.send_goal(self.locations['kitchen'], state_name="returning_kitchen")

    def return_home(self):
        self.get_logger().info("Returning to home...")
        self.send_goal(self.locations['home'], state_name="returning_home")

    # ----------------- Scenarios -----------------
    def execute_orders(self):
        # Scenario 1: no confirmation anywhere
        if self.scenario == 1:
            self.send_goal(self.locations['kitchen'], state_name="going_to_kitchen")
            for order in self.orders:
                self.send_goal(self.locations[order['table']], state_name="going_to_table")
            self.return_home()
            return

        # Scenario 2 and 3 (timeouts with confirmation)
        if self.scenario in [2, 3]:
            if not self.send_goal(self.locations['kitchen'], state_name="going_to_kitchen"):
                return
            if not self.wait_for_confirmation("Waiting for kitchen confirmation...", 8):
                self.get_logger().warn("Kitchen timeout! Going home.")
                self.return_home()
                return

            for order in self.orders:
                self.send_goal(self.locations[order['table']], state_name="going_to_table")
                if not self.wait_for_confirmation(f"Waiting for table {order['table']} confirmation...", 8):
                    if self.scenario == 2:
                        self.get_logger().warn("Table timeout → return home")
                        self.return_home()
                        return
                    if self.scenario == 3:
                        self.get_logger().warn("Table timeout → return kitchen then home")
                        self.return_to_kitchen()
                        self.return_home()
                        return
            self.return_home()
            return

        # Scenario 4: cancel handling (demonstrated by cancel_callback)
        if self.scenario == 4:
            self.send_goal(self.locations['kitchen'], state_name="going_to_kitchen")
            for order in self.orders:
                self.send_goal(self.locations[order['table']], state_name="going_to_table")
            self.return_home()
            return

        # Scenario 5: multiple orders, one kitchen, then home
        if self.scenario == 5:
            self.send_goal(self.locations['kitchen'], state_name="going_to_kitchen")
            for order in self.orders:
                self.send_goal(self.locations[order['table']], state_name="going_to_table")
            self.return_home()
            return

        # Scenario 6: skip tables with no confirmation, then kitchen+home
        if self.scenario == 6:
            self.send_goal(self.locations['kitchen'], state_name="going_to_kitchen")
            for order in self.orders:
                self.send_goal(self.locations[order['table']], state_name="going_to_table")
                if not self.wait_for_confirmation(f"Confirm at {order['table']}", 8):
                    self.get_logger().warn(f"No confirmation at {order['table']} → skipping")
                    continue
            self.return_to_kitchen()
            self.return_home()
            return

        # Scenario 7: cancel particular table, skip, then kitchen+home
        if self.scenario == 7:
            self.send_goal(self.locations['kitchen'], state_name="going_to_kitchen")
            for order in self.orders:
                if order['status'] == "canceled":
                    self.get_logger().warn(f"Skipping canceled order {order['table']}")
                    continue
                self.send_goal(self.locations[order['table']], state_name="going_to_table")
            self.return_to_kitchen()
            self.return_home()
            return


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", type=int, required=True, help="Scenario number (1-7)")
    parsed_args, unknown = parser.parse_known_args()

    rclpy.init(args=args)
    robot = ButlerRobot(parsed_args.scenario)

    # Collect orders
    while True:
        table = input("Enter table (table1/table2/table3) or 'done': ").strip()
        if table == "done":
            break
        if table not in robot.locations:
            print("Invalid table, try again.")
            continue
        order = {"table": table, "status": "new"}
        robot.orders.append(order)

    # Allow marking canceled for scenario 7
    if parsed_args.scenario == 7:
        cancel_table = input("Enter table to cancel (or none): ").strip()
        for order in robot.orders:
            if order["table"] == cancel_table:
                order["status"] = "canceled"

    robot.execute_orders()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

