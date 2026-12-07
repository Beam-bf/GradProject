import rclpy,time
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class Fixture(Node):
    def __init__(self):
        super().__init__("dashboard_spatial_gas_fixture")
        self.started=time.monotonic()
        self.map=self.create_publisher(OccupancyGrid,"/map",QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf=TransformBroadcaster(self)
        self.create_timer(.1,self.update)
    def update(self):
        t=time.monotonic()-self.started
        if t>.8:
            grid=OccupancyGrid()
            grid.header.frame_id="map"
            grid.header.stamp=self.get_clock().now().to_msg()
            grid.info.width,grid.info.height,grid.info.resolution=10,10,.5
            grid.info.origin.orientation.w=1.
            grid.data=[0]*100
            self.map.publish(grid)
        if t<6:
            tf=TransformStamped()
            tf.header.frame_id="map"
            tf.child_frame_id="base_link"
            tf.header.stamp=self.get_clock().now().to_msg()
            tf.transform.translation.x=3. if t<3 else 0.
            tf.transform.rotation.w=1.
            self.tf.sendTransform(tf)
rclpy.init()
n=Fixture()
try: rclpy.spin(n)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException): pass
finally:
 n.destroy_node()
 if rclpy.ok(): rclpy.shutdown()
