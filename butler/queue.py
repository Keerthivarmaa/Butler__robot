import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
import math
import time

class ButlerRobot(Node):
    def __init__(self):
        super().__init__('butler_robot')
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        self.locations = {
            'home': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
            'kitchen': {'x': 10.35, 'y': 0.11, 'yaw': 90.0},
            'table1': {'x': 11.25, 'y': 3.88, 'yaw': 0.0},
            'table2': {'x': 6.25, 'y': 3.77, 'yaw': 0.0},
            'table3': {'x': 2.19, 'y': 4.11, 'yaw': 0.0}
        }
        
        self.orders = []
        self.current_order = None
        self.task_status = "Idle"
    
    def add_order(self, table, requires_confirmation=False, cancelable=False):
        order = {
            'table': table,
            'requires_confirmation': requires_confirmation,
            'cancelable': cancelable,
            'status': 'new'
        }
        self.orders.append(order)
        self.get_logger().info(f"Order added for Table {table}")

    def send_goal(self, location):
        goal_msg = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = location['x']
        pose.pose.position.y = location['y']
        
        yaw = math.radians(location['yaw'])
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        goal_msg.pose = pose
        self.action_client.wait_for_server()
        return self.action_client.send_goal_async(goal_msg).result()

    def execute_orders(self):
        while self.orders:
            self.current_order = self.orders.pop(0)
            table = self.current_order['table']
            cancelable = self.current_order['cancelable']

            # Ask user if canceled
            if cancelable:
                ans = input(f"Cancel order for {table}? (yes/no): ").strip()
                if ans.lower() == "yes":
                    self.get_logger().info(f"Order for {table} canceled. Skipping...")
                    continue

            self.get_logger().info(f"Starting delivery to {table}")

            # Step 1: Move to Kitchen
            self.task_status = "Moving to Kitchen"
            self.send_goal(self.locations['kitchen'])

            # Step 2: Confirm at Kitchen if required
            if self.current_order['requires_confirmation']:
                self.get_logger().info("Waiting for confirmation at the kitchen...")
                if not self.wait_for_confirmation(timeout=10):
                    self.get_logger().info("Timeout at kitchen. Skipping this order.")
                    continue

            # Step 3: Move to Table
            self.task_status = f"Moving to {table}"
            self.send_goal(self.locations[table])

            # Step 4: Confirm at Table if required
            if self.current_order['requires_confirmation']:
                self.get_logger().info(f"Waiting for confirmation at {table}...")
                if not self.wait_for_confirmation(timeout=10):
                    self.get_logger().info(f"Timeout at {table}. Skipping delivery.")
                    continue

            self.get_logger().info(f"Delivery to {table} complete.")

        # After all orders, return Kitchen then Home
        self.return_to_kitchen()
        self.return_home()
        self.get_logger().info("All orders completed. Robot is idle.")

    def wait_for_confirmation(self, timeout):
        start_time = time.time()
        while time.time() - start_time < timeout:
            user_input = input("Confirm task completion? (yes/no): ").strip()
            if user_input.lower() == 'yes':
                return True
            elif user_input.lower() == 'no':
                return False
        return False

    def return_home(self):
        self.task_status = "Returning Home"
        self.send_goal(self.locations['home'])
        self.task_status = "Idle"

    def return_to_kitchen(self):
        self.task_status = "Returning to Kitchen"
        self.send_goal(self.locations['kitchen'])

def main(args=None):
    rclpy.init(args=args)
    robot = ButlerRobot()
    
    # Select tables at runtime
    tables = input("Enter tables for delivery (e.g., table1 table2 table3): ").strip().split()
    for t in tables:
        if t in robot.locations:
            robot.add_order(t, requires_confirmation=True, cancelable=True)
        else:
            print(f"Invalid table: {t}")

    # Execute
    if robot.orders:
        robot.execute_orders()
    
    robot.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

