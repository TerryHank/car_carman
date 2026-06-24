#!/usr/bin/env python
# encoding: utf-8

#public lib
import sys
import math
import random
import threading
from math import pi
from time import sleep
from Rosmaster_Lib import Rosmaster
try:
	from yaw_hold import YawHoldController
except ImportError:
	from yahboomcar_bringup.yaw_hold import YawHoldController

#ros lib
import rclpy
from rclpy.node import Node
from std_msgs.msg import String,Float32,Int32,Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu,MagneticField, JointState
from rclpy.clock import Clock

#from dynamic_reconfigure.server import Server
car_type_dic={
    'R2':5,
    'NONE':-1
}
IMU_RAW_SCALE = 1000.0

class yahboomcar_driver(Node):
	def __init__(self, name):
		super().__init__(name)
		global car_type_dic
		self.RA2DE = 180 / pi
		self.car = Rosmaster()
		self.car.set_car_type(5)
		self.filtered_imu_yaw = None
		self.filtered_imu_yaw_time_ns = None
		#get parameter
		self.declare_parameter('car_type', 'R2')
		self.car_type = self.get_parameter('car_type').get_parameter_value().string_value
		print (self.car_type)
		self.declare_parameter('imu_link', 'imu_link')
		self.imu_link = self.get_parameter('imu_link').get_parameter_value().string_value
		print (self.imu_link)
		self.declare_parameter('Prefix', "")
		self.Prefix = self.get_parameter('Prefix').get_parameter_value().string_value
		print (self.Prefix)
		self.declare_parameter('xlinear_limit', 1.0)
		self.xlinear_limit = self.get_parameter('xlinear_limit').get_parameter_value().double_value
		print (self.xlinear_limit)
		self.declare_parameter('min_xlinear_speed', 0.0)
		self.min_xlinear_speed = abs(self.get_parameter('min_xlinear_speed').get_parameter_value().double_value)
		print (self.min_xlinear_speed)
		self.declare_parameter('ylinear_limit', 1.0)
		self.ylinear_limit = self.get_parameter('ylinear_limit').get_parameter_value().double_value
		print (self.ylinear_limit)
		self.declare_parameter('angular_limit', 1.0)
		self.angular_limit = self.get_parameter('angular_limit').get_parameter_value().double_value
		print (self.angular_limit)
		self.declare_parameter('wheelbase', 0.36)
		self.wheelbase = self.get_parameter('wheelbase').get_parameter_value().double_value
		print (self.wheelbase)
		self.declare_parameter('max_steering_angle', 45.0)
		self.max_steering_angle = self.get_parameter('max_steering_angle').get_parameter_value().double_value
		print (self.max_steering_angle)
		self.declare_parameter('nav_use_rotvel', False)
		self.nav_use_rotvel = self.get_parameter('nav_use_rotvel').get_parameter_value().bool_value
		print (self.nav_use_rotvel)
		self.declare_parameter('linear_direction', -1.0)
		self.linear_direction = self.get_parameter('linear_direction').get_parameter_value().double_value
		if self.linear_direction >= 0:
			self.linear_direction = 1.0
		else:
			self.linear_direction = -1.0
		print (self.linear_direction)
		self.declare_parameter('yaw_hold_enabled', True)
		self.yaw_hold_enabled = self.get_parameter('yaw_hold_enabled').get_parameter_value().bool_value
		print (self.yaw_hold_enabled)
		self.declare_parameter('yaw_hold_cmd_deadband', 0.01)
		self.yaw_hold_cmd_deadband = abs(self.get_parameter('yaw_hold_cmd_deadband').get_parameter_value().double_value)
		print (self.yaw_hold_cmd_deadband)
		self.declare_parameter('yaw_hold_min_speed', 0.05)
		self.yaw_hold_min_speed = abs(self.get_parameter('yaw_hold_min_speed').get_parameter_value().double_value)
		print (self.yaw_hold_min_speed)
		self.declare_parameter('yaw_hold_kp_per_mps', 8.0)
		self.yaw_hold_kp_per_mps = self.get_parameter('yaw_hold_kp_per_mps').get_parameter_value().double_value
		print (self.yaw_hold_kp_per_mps)
		self.declare_parameter('yaw_hold_angular_limit', 0.30)
		self.yaw_hold_angular_limit = abs(self.get_parameter('yaw_hold_angular_limit').get_parameter_value().double_value)
		print (self.yaw_hold_angular_limit)
		self.yaw_hold = YawHoldController(
			enabled=self.yaw_hold_enabled,
			cmd_deadband=self.yaw_hold_cmd_deadband,
			min_speed=self.yaw_hold_min_speed,
			kp_per_mps=self.yaw_hold_kp_per_mps,
			angular_limit=self.yaw_hold_angular_limit,
		)

		#create subcriber
		self.sub_cmd_vel = self.create_subscription(Twist,"cmd_vel",self.cmd_vel_callback,1)
		self.sub_imu_filtered = self.create_subscription(Imu,"/imu/data",self.imu_filtered_callback,10)
		self.sub_RGBLight = self.create_subscription(Int32,"RGBLight",self.RGBLightcallback,100)
		self.sub_BUzzer = self.create_subscription(Bool,"Buzzer",self.Buzzercallback,100)

		#create publisher
		self.EdiPublisher = self.create_publisher(Float32,"edition",100)
		self.volPublisher = self.create_publisher(Float32,"voltage",100)
		self.staPublisher = self.create_publisher(JointState,"joint_states",100)
		self.velPublisher = self.create_publisher(Twist,"vel_raw",50)
		self.imuPublisher = self.create_publisher(Imu,"/imu/data_raw",100)
		self.magPublisher = self.create_publisher(MagneticField,"/imu/mag",100)

		#create timer
		self.timer = self.create_timer(0.1, self.pub_data)

		#create and init variable
		self.edition = Float32()
		self.edition.data = 1.0
		self.car.create_receive_threading()
	def euler_to_quaternion(self, roll, pitch, yaw):
		cy = math.cos(yaw * 0.5)
		sy = math.sin(yaw * 0.5)
		cp = math.cos(pitch * 0.5)
		sp = math.sin(pitch * 0.5)
		cr = math.cos(roll * 0.5)
		sr = math.sin(roll * 0.5)
		qw = cr * cp * cy + sr * sp * sy
		qx = sr * cp * cy - cr * sp * sy
		qy = cr * sp * cy + sr * cp * sy
		qz = cr * cp * sy - sr * sp * cy
		return qx, qy, qz, qw
	def quaternion_to_yaw(self, q):
		siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
		cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
		return math.atan2(siny_cosp, cosy_cosp)
	def imu_filtered_callback(self,msg):
		if not isinstance(msg, Imu): return
		self.filtered_imu_yaw = self.quaternion_to_yaw(msg.orientation)
		self.filtered_imu_yaw_time_ns = self.get_clock().now().nanoseconds
	#callback function
	def cmd_vel_callback(self,msg):
        # 小车运动控制，订阅者回调函数
        # Car motion control, subscriber callback function
		if not isinstance(msg, Twist): return
        # 下发线速度和角速度
        # Issue linear vel and angular vel
		# FUNC_MOTION → STM32 Ackerman_Ctrl() 解算
		# Vx: mm/s, Vy: 舵机角度(deg), Vz: 0(由固件处理)
		linear_x = max(-self.xlinear_limit, min(self.xlinear_limit, msg.linear.x))
		if abs(linear_x) > 1.0e-4:
			min_linear_x = min(abs(self.xlinear_limit), self.min_xlinear_speed)
			if abs(linear_x) < min_linear_x:
				linear_x = math.copysign(min_linear_x, linear_x)
		angular_z = max(-self.angular_limit, min(self.angular_limit, msg.angular.z))
		_, _, raw_yaw = self.car.get_imu_attitude_data()
		current_yaw = raw_yaw
		if self.filtered_imu_yaw is not None and self.filtered_imu_yaw_time_ns is not None:
			age_sec = (self.get_clock().now().nanoseconds - self.filtered_imu_yaw_time_ns) / 1000000000.0
			if age_sec < 0.5:
				current_yaw = self.filtered_imu_yaw
		angular_z = self.yaw_hold.update(linear_x, angular_z, current_yaw)
		angular_z = max(-self.angular_limit, min(self.angular_limit, angular_z))
		if abs(linear_x) > 1.0e-4:
			steering_angle = math.atan(angular_z * self.wheelbase / linear_x) * self.RA2DE
			steering_angle = max(-self.max_steering_angle, min(self.max_steering_angle, steering_angle))
		else:
			steering_angle = 0.0
		vx = linear_x * 1000.0 * self.linear_direction
		vy = -steering_angle
		self.car.set_motion(vx, vy, 0)
		# self.car.set_car_motion(vx*1.8, vy, angular)
		# self.get_logger().info("cmd_vel_callback: vx = {}, vy = {}, angular = {},".format(vx, vy, angular))
        #print(self.nav_use_rotvel)
	def RGBLightcallback(self,msg):
        # 流水灯控制，服务端回调函数 RGBLight control
		if not isinstance(msg, Int32): return
		# print ("RGBLight: ", msg.data)
		for i in range(3): self.car.set_colorful_effect(msg.data, 6, parm=1)
	def Buzzercallback(self,msg):
		if not isinstance(msg, Bool): return
		if msg.data:
			for i in range(3): self.car.set_beep(1)
		else:
			for i in range(3): self.car.set_beep(0)

	#pub data
	def pub_data(self):
		time_stamp = Clock().now()
		imu = Imu()
		twist = Twist()
		battery = Float32()
		edition = Float32()
		mag = MagneticField()
		state = JointState()
		state.header.stamp = time_stamp.to_msg()
		state.header.frame_id = "joint_states"
		if len(self.Prefix)==0:
			state.name = ["back_right_joint", "back_left_joint","front_left_steer_joint","front_left_wheel_joint",
							"front_right_steer_joint", "front_right_wheel_joint"]
		else:
			state.name = [self.Prefix+"back_right_joint",self.Prefix+ "back_left_joint",self.Prefix+"front_left_steer_joint",self.Prefix+"front_left_wheel_joint",
							self.Prefix+"front_right_steer_joint", self.Prefix+"front_right_wheel_joint"]
		
		#print ("mag: ",self.car.get_magnetometer_data())		
		edition.data = self.car.get_version()*1.0
		battery.data = self.car.get_battery_voltage()*1.0
		ax, ay, az = self.car.get_accelerometer_data()
		# self.get_logger().info("ax = {}, ay = {}, az = {} ".format(ax,ay,az))
		gx, gy, gz = self.car.get_gyroscope_data()
		# self.get_logger().info("gx = {}, gy = {}, gz = {} ".format(gx,gy,gz))
		mx, my, mz = self.car.get_magnetometer_data()
		# self.get_logger().info("mx = {}, my = {}, mz = {} ".format(mx,my,mz))
		mx = mx * 1.0
		my = my * 1.0
		mz = mz * 1.0
		roll, pitch, yaw = self.car.get_imu_attitude_data()
		vx, vy, angular = self.car.get_motion_data()
		# self.get_logger().info("get_motion_data: vx = {}, vy = {}, angular = {},".format(vx, vy, angular))
		
		# 发布陀螺仪的数据
		# Publish gyroscope data
		imu.header.stamp = time_stamp.to_msg()
		imu.header.frame_id = self.imu_link
		qx, qy, qz, qw = self.euler_to_quaternion(roll, pitch, yaw)
		imu.orientation.x = qx
		imu.orientation.y = qy
		imu.orientation.z = qz
		imu.orientation.w = qw
		# STM32 sends ICM gyro/accel SI values multiplied by 1000.
		imu.linear_acceleration.x = ax / IMU_RAW_SCALE
		imu.linear_acceleration.y = ay / IMU_RAW_SCALE
		imu.linear_acceleration.z = az / IMU_RAW_SCALE
		imu.angular_velocity.x = gx / IMU_RAW_SCALE
		imu.angular_velocity.y = gy / IMU_RAW_SCALE
		imu.angular_velocity.z = gz / IMU_RAW_SCALE

		mag.header.stamp = time_stamp.to_msg()
		mag.header.frame_id = self.imu_link
		mag.magnetic_field.x = mx*1.0
		mag.magnetic_field.y = my*1.0
		mag.magnetic_field.z = mz*1.0
		
		# 将小车当前的线速度和角速度发布出去
		# Publish the current linear vel and angular vel of the car
		twist.linear.x = vx * self.linear_direction    #velocity in axis 
		twist.linear.y = vy*1000*1.0   #steer angle
		#twist.linear.y = vy   #steer angle
		#twist.angular.z = angular
		twist.angular.z = angular*1.0    #this is invalued
		self.velPublisher.publish(twist)
		# print("ax: %.5f, ay: %.5f, az: %.5f" % (ax, ay, az))
		# print("gx: %.5f, gy: %.5f, gz: %.5f" % (gx, gy, gz))
		# print("mx: %.5f, my: %.5f, mz: %.5f" % (mx, my, mz))
		# rospy.loginfo("battery: {}".format(battery))
		# rospy.loginfo("vx: {}, vy: {}, angular: {}".format(twist.linear.x, twist.linear.y, twist.angular.z))
		self.imuPublisher.publish(imu)
		self.magPublisher.publish(mag)
		self.volPublisher.publish(battery)
		self.EdiPublisher.publish(edition)
		
		#turn to radis
		steer_radis = vy*1000.0*3.1416/180.0
		state.position = [0.0, 0.0, steer_radis, 0.0, steer_radis, 0.0]
		if not vx == angular == 0:
			i = random.uniform(-3.14, 3.14)
			state.position = [i, i, steer_radis, i, steer_radis, i]
		self.staPublisher.publish(state)
			
def main():
	rclpy.init() 
	driver = yahboomcar_driver('driver_node')
	rclpy.spin(driver)

'''if __name__ == '__main__':
	main()'''

		
		
