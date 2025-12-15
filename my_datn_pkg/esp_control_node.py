#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class ESPControlNode(Node):
    """
    Node trung gian: relay giữa cleaning_manager <-> ESP2 (qua micro-ROS topics).
    - Subscribe: /esp_motor_cmd    (from cleaning_manager)
    - Publish:   /esp2/command     (to ESP2 via micro-ROS)
    - Subscribe: /esp2/status      (from ESP2 -> ESP1 -> ESP2)
    - Publish:   /esp_motor_status (to cleaning_manager)
    """

    def __init__(self):
        super().__init__('esp_control_node')

        self.cmd_from_sys_topic = 'esp_motor_cmd'   
        self.cmd_to_esp2_topic = 'esp2/command'     
        self.status_from_esp2_topic = 'esp2/status' 
        self.status_to_sys_topic = 'esp_motor_status' 

        self.cmd_sub = self.create_subscription(
            String,
            self.cmd_from_sys_topic,
            self.handle_system_cmd,
            10
        )

        self.cmd_pub_to_esp2 = self.create_publisher(String, self.cmd_to_esp2_topic, 10)

        self.status_sub_from_esp2 = self.create_subscription(
            String,
            self.status_from_esp2_topic,
            self.handle_esp2_status,
            10
        )

        self.status_pub_to_sys = self.create_publisher(String, self.status_to_sys_topic, 10)

        self.get_logger().info("ESP Control Node started. Bridging topics:")
        self.get_logger().info(f"  {self.cmd_from_sys_topic} -> {self.cmd_to_esp2_topic}")
        self.get_logger().info(f"  {self.status_from_esp2_topic} -> {self.status_to_sys_topic}")

    def handle_system_cmd(self, msg: String):
        cmd = msg.data.strip()
        self.get_logger().info(f"Relaying system command to ESP2: '{cmd}'")
        out = String()
        out.data = cmd
        self.cmd_pub_to_esp2.publish(out)

    def handle_esp2_status(self, msg: String):
        status = msg.data.strip()
        self.get_logger().info(f"Received status from ESP2: '{status}' -> forwarding to system topic")
        out = String()
        out.data = status
        self.status_pub_to_sys.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ESPControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
