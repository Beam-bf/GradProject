"""ROS 2 Jazzy node "frame_player": plays a scripted SIMULATED approach. NOT yet run inside ROS 2.

No Gazebo, TF or /scan needed. Each step publishes:
  thermal/range  std_msgs/Float32, metres to the target (typed in by the script)
  thermal/image  sensor_msgs/Image, 32FC1, 24 x 32, degrees C (SIMULATED picture)
Script: hot target (150 C, 10 cm) at 3.0, 2.5, 2.0, 1.5, 1.0, 0.8, 0.5 m,
then warm target (45 C, 20 cm) at the same distances, then it repeats.
Expected decisions (simulated): hot is MOVE_CLOSER beyond 1 m and HAZARD at 1 m or closer.
The warm target is ALSO flagged far away (MOVE_CLOSER at 1.5 to 3.0 m) and is cleared
(SAFE) at 1.0 m or closer. So "warm" is not SAFE all the way; the close look clears it.
Parameters: rate_hz (2.0), lens ("BAA" wide or "BAB" narrow), seed (-1 = random).
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

from hazard_ai.approach import STEPS, ScriptedFrames, describe


class FramePlayer(Node):
    def __init__(self):
        super().__init__("frame_player")
        self.declare_parameter("rate_hz", 2.0)
        self.declare_parameter("lens", "BAA")
        self.declare_parameter("seed", -1)
        g = lambda k: self.get_parameter(k).value
        seed = int(g("seed"))
        self.frames = ScriptedFrames(str(g("lens")), None if seed < 0 else seed)
        self.step = 0
        self.pub_range = self.create_publisher(Float32, "thermal/range", 10)
        self.pub_image = self.create_publisher(Image, "thermal/image", 10)
        self.create_timer(1.0 / max(float(g("rate_hz")), 0.1), self.tick)
        self.get_logger().info("SIMULATED HEAT: scripted approach, {} steps per loop, lens {}. "
                               "Temperatures are typed in, not measured.".format(len(STEPS), g("lens")))

    def tick(self):
        target, distance_m = STEPS[self.step % len(STEPS)]
        self.step += 1
        frame = self.frames.frame(target, distance_m)
        img = Image(height=24, width=32, encoding="32FC1", is_bigendian=0, step=32 * 4,
                    data=frame.astype("<f4").tobytes())
        img.header.stamp, img.header.frame_id = self.get_clock().now().to_msg(), "thermal_camera"
        self.pub_range.publish(Float32(data=float(distance_m)))      # range first; the detector still checks its age
        self.pub_image.publish(img)
        self.get_logger().info("SIMULATED step {}: {}".format(self.step, describe(target, distance_m)))


def main(args=None):
    rclpy.init(args=args)
    node = FramePlayer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
