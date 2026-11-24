#!/usr/bin/env python
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
#
"""
handle a wheel odometry pseudo sensor

Synthesizes per-wheel encoder rates from the ground-truth vehicle motion
(ideal rolling, no slip): the contact-point velocity of each wheel is
reconstructed from the body twist via rigid-body kinematics, projected onto
the wheel heading (body yaw + physics steer angle), and divided by the wheel
radius. CARLA does not expose the physics engine's actual wheel omega, so
slip dynamics are not reproduced; add measurement noise downstream.
"""

import math

import carla
import numpy as np

from carla_ros_bridge.pseudo_actor import PseudoActor

from carla_msgs.msg import CarlaWheelOdometry


class WheelOdometrySensor(PseudoActor):

    """
    Pseudo wheel odometry (encoder) sensor
    """

    def __init__(self, uid, name, parent, node):
        """
        Constructor

        :param uid: unique identifier for this object
        :type uid: int
        :param name: name identiying the sensor
        :type name: string
        :param parent: the parent of this
        :type parent: carla_ros_bridge.Parent
        :param node: node-handle
        :type node: carla_ros_bridge.CarlaRosBridge
        """
        super(WheelOdometrySensor, self).__init__(uid=uid,
                                                  name=name,
                                                  parent=parent,
                                                  node=node)

        self.wheel_odom_publisher = node.new_publisher(CarlaWheelOdometry,
                                                       self.get_topic_prefix(),
                                                       qos_profile=10)

    def destroy(self):
        super(WheelOdometrySensor, self).destroy()
        self.node.destroy_publisher(self.wheel_odom_publisher)

    @staticmethod
    def get_blueprint_name():
        """
        Get the blueprint identifier for the pseudo sensor
        :return: name
        """
        return "sensor.pseudo.wheel_odom"

    def update(self, frame, timestamp):
        """
        Function (override) to update this object.
        """
        try:
            vehicle = self.parent.carla_actor
            velocity = vehicle.get_velocity()              # m/s, world (UE)
            angular = vehicle.get_angular_velocity()       # deg/s, world (UE)
            transform = vehicle.get_transform()
            physics = vehicle.get_physics_control()
        except AttributeError:
            # parent actor disappeared, do not publish
            self.node.logwarn(
                "WheelOdometrySensor could not publish. Parent actor {} not found".format(
                    self.parent.uid))
            return

        # all math in right-handed ROS coords: UE -> ROS is (x, -y, z) for
        # vectors and (rx, -ry, -rz) for angular rates (see carla_common)
        v_ros = np.array([velocity.x, -velocity.y, velocity.z])
        w_ros = np.radians([angular.x, -angular.y, -angular.z])
        p_actor = np.array([transform.location.x,
                            -transform.location.y,
                            transform.location.z])
        yaw = -math.radians(transform.rotation.yaw)
        pitch = math.radians(transform.rotation.pitch)
        roll = math.radians(transform.rotation.roll)
        # body->world rotation (ROS frame, ZYX order), same as carla_common
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cr, sr = math.cos(roll), math.sin(roll)
        rotation = np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]])

        msg = CarlaWheelOdometry()
        msg.header = self.get_msg_header(timestamp=timestamp)
        for i, wheel in enumerate(physics.wheels):
            # physics wheel position is world, in cm
            p_wheel = np.array([wheel.position.x,
                                -wheel.position.y,
                                wheel.position.z]) / 100.0
            radius = wheel.radius / 100.0
            # UE steer positive = right; flip to ROS (CCW/left positive).
            # Sign verified in simulation against the GT contact-point
            # velocity direction.
            steer = -math.radians(vehicle.get_wheel_steer_angle(
                carla.VehicleWheelLocation(i)))
            # wheel heading in world = body yaw + steer, on the body xy-plane
            heading = rotation.dot(
                np.array([math.cos(steer), math.sin(steer), 0.0]))
            # rigid-body contact point velocity, projected on wheel heading
            v_wheel = v_ros + np.cross(w_ros, p_wheel - p_actor)
            msg.wheel_omega.append(float(v_wheel.dot(heading)) / radius)
            msg.wheel_steer.append(steer)
            msg.wheel_radius.append(radius)

        self.wheel_odom_publisher.publish(msg)
