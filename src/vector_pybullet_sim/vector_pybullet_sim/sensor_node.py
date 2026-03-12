import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from geometry_msgs.msg import Twist
import pybullet as p
import pybullet_data
import numpy as np
from scipy.spatial.transform import Rotation as R
from tf_transformations import quaternion_from_euler
import math
import threading


WHEELBASE = 0.048  # meters
MAX_WHEEL_SPEED_MMPS = 230

class SimSensors:
    
    def __init__(self, node: Node, robot_id: int):
        self.node = node
        self.robot_id = robot_id

        for wheel_joint in [3, 4, 5, 6]:  # front/rear left/right wheel links
            p.changeDynamics(self.robot_id, wheel_joint, lateralFriction=0.0)

        #state 
        self.linear_vel = 0.0
        self.angular_vel = 0.0

        # URDF
        self.front_left = 3
        self.front_right = 4
        self.rear_left = 5
        self.rear_right = 6

        self.left_track = 7
        self.right_track = 8

        self.front_radius = 0.01314
        self.rear_radius = 0.008995
        self.max_force = 20.0

        self.last_pos, self.last_orn = p.getBasePositionAndOrientation(self.robot_id)
        self.last_time = node.get_clock().now()

        self.cmd_lock = threading.Lock()


        # Publishers 
        self.odom_pub = node.create_publisher(Odometry, '/odom', 10)
        self.range_pub = node.create_publisher(Range, "/proximity/range", 10)

        # Subscribe to cmd_vel
        self.cmd_sub = node.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.current_twist = Twist()  # store last command

        
        # Timers 
        self.node.create_timer(0.02, self.publish_odometry)   # 50Hz
        self.node.create_timer(0.05, self.publish_range)      # 20Hz
        self.node.create_timer(0.02, self.apply_cmd_vel)      # 50Hz


    def cmd_vel_cb(self, msg: Twist):
        """Store latest teleop commands"""
        self.linear_vel = msg.linear.x
        self.angular_vel = msg.angular.z


    def apply_cmd_vel(self):
        """Apply linear and angular velocity correctly in world frame."""
        v = self.linear_vel        # forward/backward in robot frame
        omega = self.angular_vel   # rotation around Z

        # Get current orientation
        pos, orn = p.getBasePositionAndOrientation(self.robot_id)
        rot_matrix = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)

        # Forward direction in world frame
        forward_world = rot_matrix[:, 0]  # X-axis of robot in world coordinates

        # Linear velocity in world frame
        lin_vel_world = forward_world * v

        # Apply
        p.resetBaseVelocity(
            self.robot_id,
            linearVelocity=lin_vel_world.tolist(),
            angularVelocity=[0, 0, omega]
        )

        # # Convert 
        # fl = v_left / self.front_radius
        # rl = v_left / self.rear_radius
        # fr = v_right / self.front_radius
        # rr = v_right / self.rear_radius

        # # Pybullet
        # p.setJointMotorControl2(
        #     bodyUniqueId=self.robot_id,
        #     jointIndex=self.front_left,
        #     controlMode=p.VELOCITY_CONTROL,
        #     targetVelocity=fl,
        #     force=self.max_force
        # )
        # p.setJointMotorControl2(
        #     bodyUniqueId=self.robot_id,
        #     jointIndex=self.rear_left,
        #     controlMode=p.VELOCITY_CONTROL,
        #     targetVelocity=rl,
        #     force=self.max_force
        # )
        # p.setJointMotorControl2(
        #     bodyUniqueId=self.robot_id,
        #     jointIndex=self.front_right,
        #     controlMode=p.VELOCITY_CONTROL,
        #     targetVelocity=fr,
        #     force=self.max_force
        # )
        # p.setJointMotorControl2(
        #     bodyUniqueId=self.robot_id,
        #     jointIndex=self.rear_right,
        #     controlMode=p.VELOCITY_CONTROL,
        #     targetVelocity=rr,
        #     force=self.max_force
        # )



    def publish_odometry(self):
        now = self.node.get_clock().now()
        pos, orn = p.getBasePositionAndOrientation(self.robot_id)
        lin_vel, ang_vel = p.getBaseVelocity(self.robot_id)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"

        odom.pose.pose.position.x = pos[0]
        odom.pose.pose.position.y = pos[1]
        odom.pose.pose.position.z = pos[2]

        odom.pose.pose.orientation.x = orn[0]
        odom.pose.pose.orientation.y = orn[1]
        odom.pose.pose.orientation.z = orn[2]
        odom.pose.pose.orientation.w = orn[3]

        odom.twist.twist.linear.x = lin_vel[0]
        odom.twist.twist.angular.z = ang_vel[2]

        self.odom_pub.publish(odom)


        # PROXIMITY SENSOR: ---_### NEED TO MOVE SENSOR TOWARDS THE HEAD OF THE VECTOR to reflect cureent robot
        # Vals taken from here: https://vector.ikkez.de/generated/anki_vector.proximity.html 
    def publish_range(self):
        now = self.node.get_clock().now()
        pos, orn = p.getBasePositionAndOrientation(self.robot_id)
        rot_matrix = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
        forward = rot_matrix[:, 0]  # X axis in robot frame

        fov_deg = 25
        max_range = 1.2
        min_range = 0.03

        angles = [-fov_deg/2, 0, fov_deg/2]
        distances = []

        for angle in angles:
            rad = math.radians(angle)
            cos_a, sin_a = math.cos(rad), math.sin(rad)
            dir_vec = [
                forward[0]*cos_a - forward[1]*sin_a,
                forward[0]*sin_a + forward[1]*cos_a,
                forward[2]
            ]
            ray_to = [pos[0] + dir_vec[0]*max_range,
                      pos[1] + dir_vec[1]*max_range,
                      pos[2] + dir_vec[2]*max_range]
            hit = p.rayTest(pos, ray_to)[0]
            if hit[0] != -1:
                distances.append(max_range * hit[2])
            else:
                distances.append(max_range)

        distance_m = min(distances)

        range_msg = Range()
        range_msg.header.stamp = now.to_msg()
        range_msg.header.frame_id = "base_footprint"
        range_msg.radiation_type = Range.INFRARED
        range_msg.min_range = min_range
        range_msg.max_range = max_range
        range_msg.range = distance_m

        self.range_pub.publish(range_msg)

        