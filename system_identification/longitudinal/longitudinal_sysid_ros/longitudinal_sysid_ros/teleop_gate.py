"""Manual driving for the experiments that command the VESC directly.

Their launch files run the usual teleop chain, with `ackermann_to_vesc` publishing on the
experiment node's `~/teleop/speed` and `~/teleop/servo`. The gate forwards those to the VESC only
while it is open, i.e. while no experiment runs.
"""
from std_msgs.msg import Float64


class TeleopGate:
    def __init__(self, node):
        self.node = node
        self.open = True
        self.speed_pub = node.create_publisher(Float64, '/commands/motor/speed', 1)
        self.servo_pub = node.create_publisher(Float64, '/commands/servo/position', 1)
        node.create_subscription(Float64, '~/teleop/speed', self.forward(self.speed_pub), 1)
        node.create_subscription(Float64, '~/teleop/servo', self.forward(self.servo_pub), 1)

    def forward(self, pub):
        def cb(msg):
            if self.open:
                pub.publish(msg)
        return cb

    def check_alone(self):
        """Raise SystemExit if anything else commands the speed, e.g. base_system."""
        # the gate has one publisher there: any other, even from a node with the same name, is
        # not this node's
        if self.node.count_publishers('/commands/motor/speed') > 1:
            self.node.get_logger().fatal(
                "Something else publishes speed commands: stop base_system first")
            raise SystemExit
