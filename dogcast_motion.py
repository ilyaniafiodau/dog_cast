"""Relay Nav2 velocities to Dogzilla and provide a latched terminal stop."""
import math
import signal
import time

NAV_VELOCITY = "/dogcast/nav_velocity"
BASE_VELOCITY = "/cmd_vel"
MOTION_PERMISSION = "/dogcast/motion_permission"
STOP_LATCH = "/dogcast/stop_latched"
MAX_FORWARD = 0.10
MAX_TURN = 0.40
IDLE, HOLD, DRIVE = range(3)
WATCHDOG_SECONDS = 0.4


class MotionGate:
    def __init__(self, send_velocity, publish_latch):
        self.send_velocity = send_velocity
        self.publish_latch = publish_latch
        self.latched = False
        self.permission = HOLD
        self.last_permission = self.last_command = float("-inf")
        self.last_zero = float("-inf")
        self.publish_latch(False)

    def update_permission(self, permission, now):
        if self.permission == DRIVE and permission != DRIVE:
            self.zero(now)
        self.permission = permission
        self.last_permission = now

    def forward(self, forward, turn, now):
        if self.latched or not self.permitted(now):
            return
        if not (math.isfinite(forward) and math.isfinite(turn)):
            self.zero(now)
            return
        forward = min(MAX_FORWARD, max(0.0, forward))
        turn = max(-MAX_TURN, min(MAX_TURN, turn))
        self.send_velocity(forward, turn)
        self.last_command = now

    def permitted(self, now):
        return self.permission == DRIVE and now - self.last_permission <= WATCHDOG_SECONDS

    def tick(self, now):
        if (self.latched or not self.permitted(now)
                or now - self.last_command > WATCHDOG_SECONDS):
            if now - self.last_zero >= 0.2:
                self.zero(now)

    def zero(self, now):
        self.send_velocity(0.0, 0.0)
        self.last_zero = now

    def stop(self, now):
        self.latched = True
        self.zero(now)
        self.publish_latch(True)

    def resume(self, now):
        if self.latched and (self.permission != IDLE or now - self.last_permission > WATCHDOG_SECONDS):
            return False
        self.latched = False
        self.publish_latch(False)
        return True


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import Bool, UInt8
    from std_srvs.srv import Trigger

    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("dogcast_motion")
    velocity = node.create_publisher(Twist, BASE_VELOCITY, 1)
    latch = node.create_publisher(Bool, STOP_LATCH,
                                  QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def publish_velocity(forward, turn):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = forward, turn
        velocity.publish(cmd)

    gate = MotionGate(publish_velocity, lambda stopped: latch.publish(Bool(data=stopped)))

    def stop(_request, response):
        gate.stop(time.monotonic())
        response.success = True
        response.message = "DogCast stopped. Motion is latched off."
        node.get_logger().warning(response.message)
        return response

    def resume(_request, response):
        response.success = gate.resume(time.monotonic())
        response.message = ("Stop cleared. Confirm a new route." if response.success
                            else "Wait for the DogCast bridge to finish canceling the route.")
        return response

    node.create_subscription(Twist, NAV_VELOCITY,
                             lambda cmd: gate.forward(cmd.linear.x, cmd.angular.z, time.monotonic()), 1)
    node.create_subscription(UInt8, MOTION_PERMISSION,
                             lambda msg: gate.update_permission(msg.data, time.monotonic()), 1)
    node.create_service(Trigger, "/dogcast/stop", stop)
    node.create_service(Trigger, "/dogcast/resume", resume)
    node.create_timer(0.05, lambda: gate.tick(time.monotonic()))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        gate.stop(time.monotonic())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
