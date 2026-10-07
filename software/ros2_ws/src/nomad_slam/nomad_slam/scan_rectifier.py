import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
import math


class ScanRectifier(Node):
    def __init__(self):
        super().__init__('rectifier')

        self.current_pitch = 0.0
        self.lidar_height = 0.1375
        self.floor_threshold = 0.05
        self.ceiling_threshold = 2.0

        # Subscription to /scan topic
        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_rectifier_callback,
            10
        )

        # Subscription to /imu topic
        self.imu_subscription = self.create_subscription(
            Imu,
            '/imu',
            self.imu_data_callback,
            10
        )

        # Publisher for rectified scan
        self.rectified_scan_publisher = self.create_publisher(
            LaserScan,
            '/scan_rectified',
            10
        )

    # Correct indentation — class method, not nested inside __init__
    def imu_data_callback(self, msg: Imu):
        x = msg.orientation.x
        y = msg.orientation.y
        z = msg.orientation.z
        w = msg.orientation.w

        sinp = 2.0 * (w * y - z * x)
        sinp = max(-1.0, min(1.0, sinp))
        self.current_pitch = math.asin(sinp)
        self.get_logger().info(f"Pitch: {math.degrees(self.current_pitch):.2f} degrees")

    # Correct indentation — class method, not nested inside __init__
    def scan_rectifier_callback(self, msg: LaserScan):
        pitch = self.current_pitch
        sin_pitch = math.sin(pitch)
        cos_pitch = math.cos(pitch)

        rectified_beams = []

        for i, r in enumerate(msg.ranges):
            if r == 0.0 or math.isinf(r) or math.isnan(r):
                rectified_beams.append(0.0)
                continue

            beam_angle = msg.angle_min + i * msg.angle_increment
            x_beam = r * math.cos(beam_angle)
            z_beam = self.lidar_height - (x_beam * sin_pitch)

            if z_beam < self.floor_threshold or z_beam > self.ceiling_threshold:
                rectified_beams.append(0.0)
                continue

            # Apply pitch correction to range — was missing entirely
            r_corrected = r * cos_pitch
            rectified_beams.append(r_corrected)

        rectified_scan = LaserScan()
        rectified_scan.header = msg.header
        rectified_scan.angle_min = msg.angle_min
        rectified_scan.angle_max = msg.angle_max
        rectified_scan.angle_increment = msg.angle_increment
        rectified_scan.time_increment = msg.time_increment
        rectified_scan.scan_time = msg.scan_time
        rectified_scan.range_min = msg.range_min
        rectified_scan.range_max = msg.range_max
        rectified_scan.ranges = rectified_beams
        rectified_scan.intensities = msg.intensities

        # Call publish() on the publisher, not the publisher itself
        self.rectified_scan_publisher.publish(rectified_scan)


def main(args=None):
    rclpy.init(args=args)
    node = ScanRectifier()

    # Use simple spin — MultiThreadedExecutor not needed here
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()