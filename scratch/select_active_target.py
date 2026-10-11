import rclpy
from rclpy.node import Node
from messages.msg import TrackedTargetArray
from messages.srv import SelectTarget

class TargetSelector(Node):
    def __init__(self):
        super().__init__('target_selector_helper')
        self.sub = self.create_subscription(
            TrackedTargetArray,
            '/targets/tracked',
            self.callback,
            10
        )
        self.client = self.create_client(SelectTarget, '/mission/select_target')
        self.selected = False
        self.get_logger().info("Target Selector Helper initialized.")

    def callback(self, msg):
        if self.selected:
            return
        if not msg.targets:
            return
        
        # Select the most confident target that is actively visible (fresh)
        stable_targets = [t for t in msg.targets if t.confidence > 0.4 and t.age_seconds < 1.0]
        if not stable_targets:
            return
        
        target = stable_targets[0]
        self.get_logger().info(f"Selecting target ID {target.target_id} (confidence: {target.confidence:.2f}, age: {target.age_seconds:.1f}s)")
        
        self.selected = True
        
        # Call service
        req = SelectTarget.Request()
        req.target_id = target.target_id
        
        self.client.wait_for_service()
        future = self.client.call_async(req)
        future.add_done_callback(self.service_done)

    def service_done(self, future):
        try:
            response = future.result()
            self.get_logger().info(f"Service call response: success={response.success}, message={response.message}")
        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")
        # Terminate node execution
        self.get_logger().info("Done. Shutting down.")
        rclpy.shutdown()

def main():
    rclpy.init()
    node = TargetSelector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Exception: {e}")

if __name__ == '__main__':
    main()
