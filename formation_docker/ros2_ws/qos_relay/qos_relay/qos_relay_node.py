import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped


class QoSRelay(Node):
    """Relays BEST_EFFORT VRPN pose topics to RELIABLE ones.

    The drone list is now a ROS2 parameter (`drone_names`) instead of a
    hardcoded constant, specifically so adding MAV4 later is a launch-arg
    change, not a source edit + rebuild on the ground station.
    """

    def __init__(self):
        super().__init__('qos_relay')
        self.declare_parameter('drone_names', ['MAV1', 'MAV2', 'MAV3'])
        drones = self.get_parameter('drone_names').get_parameter_value().string_array_value

        sub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )
        pub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )
        self.pubs = {}
        for name in drones:
            sub_topic = f'/vrpn_mocap/{name}/pose'
            pub_topic = f'/vrpn_mocap/{name}/pose_reliable'
            self.pubs[name] = self.create_publisher(PoseStamped, pub_topic, pub_qos)
            self.create_subscription(
                PoseStamped, sub_topic,
                lambda msg, n=name: self.pubs[n].publish(msg),
                sub_qos
            )
            self.get_logger().info(f'Relay setup: {sub_topic} -> {pub_topic}')

        if not drones:
            self.get_logger().error('drone_names parameter is empty -- nothing to relay!')


def main():
    rclpy.init()
    node = QoSRelay()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
