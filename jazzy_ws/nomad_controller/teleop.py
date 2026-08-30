import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu

import serial
from serial import EIGHTBITS, PARITY_NONE, STOPBITS_ONE
import time
import struct

class Teleop(Node):

    def __init__(self):
        super().__init__('teleop')

        #Define and Configure UART Port
        self.port = serial.Serial(
            port='/dev/ttyAMA0', 
            baudrate=115200, 
            bytesize=EIGHTBITS, 
            parity=PARITY_NONE, 
            stopbits=STOPBITS_ONE, 
            timeout=None, 
            xonxoff=False, 
            rtscts=False, 
            write_timeout=None, 
            dsrdtr=False, 
            inter_byte_timeout=None,
            exclusive=None
        )

        #Subsription to Twist Topic
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.vel_cmd_callback, 
            10
        )
        self.subscription  # prevent unused variable warning

        #Publisher to IMU Topic
        self.publisher = self.create_publisher(
            Imu,
            '/imu',
            10
        )
        #Define Timer to for IMU Reading and Publishing at 100Hz
        self.timer = self.create_timer(
            0.01,
            self.imu_data_callback,
        )

    #Callback Function for Transmiting Velocity Commands
    def vel_cmd_callback(self, msg:Twist):
        linear = msg.linear.x
        angular = msg.angular.z

        #Transmit Payload and Read Pitch Over UART
        try:
            self.port.write(struct.pack('<2f', linear, angular))
        except serial.SerialException as e:
            self.get_logger().warn(f"UART write failed: {e}")
        
        #Print Data Being Transmitted
        self.get_logger().info(f"Forwarded: Linear={linear:.2f} Angular={angular:.2f}")

    #Callback Function for Receiving IMU Data
    def imu_data_callback(self):
        
        if self.port.in_waiting < struct.calcsize('ffff'):
            return

        try:
            x, y, z, w = struct.unpack('ffff', self.port.read(struct.calcsize('ffff')))
        except serial.SerialException as e:
            self.get_logger().warn(f"UART Read Failed: {e}")
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        msg.orientation.x = x
        msg.orientation.y = y
        msg.orientation.z = z
        msg.orientation.w = w

        # Covriance Set to 0
        msg.orientation_covariance = [0.0] * 9
        msg.angular_velocity_covariance = [-1.0] * 9  # -1 means not provided
        msg.linear_acceleration_covariance = [-1.0] * 9

        self.publisher.publish(msg)

        #Print IMU Data Being Published
        self.get_logger().info(f"IMU published: x={x:.3f} y={y:.3f} z={z:.3f} w={w:.3f}")

    # Node Destroying Function
    def destroy_node(self): 
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = Teleop()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
