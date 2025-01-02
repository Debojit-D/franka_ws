#! /usr/bin/python3
import os
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import (
        Buffer,
        TransformListener,
        LookupException,
        ConnectivityException,
        ExtrapolationException
)

from math import *

class quaternion():
    def __init__(self, w=0.0, x=0.0, y=0.0, z=0.0):
        self.w = float(w)
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    def __abs__(self):
        return (self.w*self.w + self.x*self.x + self.y*self.y + self.z*self.z)**0.5

    def __repr__(self):
        return f'[{self.w} {self.x}i {self.y}j {self.z}k]'

    def __mul__(self, q):
        if type(q) in (int, float):
            return quaternion(self.w*q, self.x*q, self.y*q, self.z*q)
        if type(q) == type(self):
            w = self.w*q.w - self.x*q.x - self.y*q.y - self.z*q.z
            x = self.w*q.x + self.x*q.w + self.y*q.z - self.z*q.y
            y = self.w*q.y + self.y*q.w + self.z*q.x - self.x*q.z
            z = self.w*q.z + self.z*q.w + self.x*q.y - self.y*q.x
            return quaternion(w, x, y, z)

        raise Exception()

    def __rmul__(self, q):
        if type(q) in (int, float):
            return quaternion(self.w*q, self.x*q, self.y*q, self.z*q)
        if type(q) == type(self):
            return q * self
        raise Exception()

    def __neg__(self):
        return quaternion(-self.w, -self.x, -self.y, -self.z)

    def __truediv__(self, a):
        if type(a) in (int, float):
            return quaternion(self.w/a, self.x/a, self.y/a, self.z/a)
        raise Exception()

    def __add__(self, q):
        if type(q) in (int, float):
            return quaternion(self.w + q, self.x, self.y, self.z)
        if type(q) == type(self):
            return quaternion(self.w+q.w, self.x+q.x, self.y+q.y, self.z+q.z)
        raise Exception()

    def __sub__(self, q):
        if type(q) in (int, float):
            return quaternion(self.w-q, self.x, self.y, self.z)
        if type(q) == type(self):
            return quaternion(self.w-q.w, self.x-q.x, self.y-q.y, self.z-q.z)
        raise Exception()

    def __rsub__(self, q):
        if type(q) in (int, float):
            return quaternion(-self.w+q, -self.x, -self.y, -self.z)
        if type(q) == type(self):
            return quaternion(-self.w+q.w, -self.x+q.x, -self.y+q.y, -self.z+q.z)
        raise Exception()

    def conjugate(self):
        return quaternion(self.w, -self.x, -self.y, -self.z)

    def copy(self):
        return quaternion(self.w, self.x, self.y, self.z)

class RotationMapper(Node):
    def __init__(self):
        super().__init__('rotation_mapper_node')

        self.declare_parameter('franka_ee_frame', 'fr3_left_link8')
        self.declare_parameter('exo_ee_frame', 'exo_left_link8')
        self.declare_parameter('path', '')

        self.franka_ee_frame = self.get_parameter('franka_ee_frame').get_parameter_value().string_value
        self.exo_ee_frame = self.get_parameter('exo_ee_frame').get_parameter_value().string_value
        self.path = self.get_parameter('path').get_parameter_value().string_value

        if (not self.path):
            self.get_logger().error("Path not set")
            raise Exception()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.franka_timer = self.create_timer(1/1000, self.franka_timer_callback)
        self.exo_timer = self.create_timer(1/1000, self.exo_timer_callback)
        self.main_timer = self.create_timer(1/1000, self.main_timer_callback)

    def franka_timer_callback(self):
        try:
            transform: TransformStamped = self.tf_buffer.lookup_transform(
                "world",
                self.franka_ee_frame,
                rclpy.time.Time()
            )

            rotation = transform.transform.rotation
            self.franka_quaternion = quaternion(
                        w=rotation.w,
                        x=rotation.x,
                        y=rotation.y,
                        z=rotation.z)

        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f"Could not find transform: {str(e)}")

    def exo_timer_callback(self):
        try:
            transform: TransformStamped = self.tf_buffer.lookup_transform(
                "world",
                self.exo_ee_frame,
                rclpy.time.Time()
            )

            rotation = transform.transform.rotation
            self.exo_quaternion = quaternion(
                        w=rotation.w,
                        x=rotation.x,
                        y=rotation.y,
                        z=rotation.z)

        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(f"Could not find transform: {str(e)}")

    def main_timer_callback(self):
        skip: bool = False
        if (not hasattr(self, "franka_quaternion")):
            self.get_logger().warn(f"franka_quaternion not set")
            skip = True

        if (not hasattr(self, "exo_quaternion")):
            self.get_logger().warn(f"exo_quaternion not set")
            skip = True

        if (skip):
            return

        mapping_quaternion = self.exo_quaternion.conjugate() * self.franka_quaternion
        data = {"mapped_quaternion": {
                "w": mapping_quaternion.w,
                "x": mapping_quaternion.x,
                "y": mapping_quaternion.y,
                "z": mapping_quaternion.z
            }
        }

        with open(self.path, 'w') as file:
            yaml.dump(data, file)

        self.get_logger().info(f"Saved quaternion to {self.path}")

def main(args=None):
    rclpy.init(args=args)
    node = RotationMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main(os.sys.argv)


