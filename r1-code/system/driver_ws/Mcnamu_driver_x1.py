#!/usr/bin/env python
# encoding: utf-8

#public lib
import sys
import math
import random
import threading
from math import pi
from time import sleep
import time
from Rosmaster_Lib import Rosmaster

#ros lib
import rclpy
from rclpy.node import Node
from std_msgs.msg import String,Float32,Int32,Bool,Int32MultiArray
from geometry_msgs.msg import Twist,Vector3Stamped,TwistStamped
from sensor_msgs.msg import Imu,MagneticField, JointState
from rclpy.clock import Clock

#from dynamic_reconfigure.server import Server
car_type_dic={
    'R2':5,
    'X1':4,
    'X3':1,
    'NONE':-1
}
class yahboomcar_driver(Node):
	def _dev_id(self):
		"""(target, inode) of /dev/myserial, or None while it is missing."""
		import os
		try:
			p = os.path.realpath("/dev/myserial")
			return (p, os.stat(p).st_ino)
		except Exception:
			return None

	def _usb_watchdog(self):
		import time, serial
		while True:
			time.sleep(0.5)
			try:
				now = self._dev_id()
				if now is None or now == self._ser_id:
					continue
				time.sleep(1.0)                          # let udev finish the new device
				now = self._dev_id()
				if now is None:
					continue
				self.get_logger().warn("USB WATCHDOG: motor board %s -> %s - reopening" % (self._ser_id, now))
				try:
					self.car.ser.close()
				except Exception:
					pass
				self.car.ser = serial.Serial("/dev/myserial", 115200)
				self.car._Rosmaster__uart_state = 0          # 17:35: else create_receive_threading() does NOTHING (it spun)
				self.car.create_receive_threading()
				self._ser_id = now
				self.get_logger().warn("USB WATCHDOG: reopened %s, receive thread restarted" % now[0])
				self._servos_zero("board reopened")     # FPMS 2026-11-20: a re-enumerated board starts its servos again
			except Exception as e:
				self.get_logger().error("USB WATCHDOG: %s" % e)
				time.sleep(1.0)

	def _servos_zero(self, why):
		"""FPMS 2026-11-20 operator: "at boot, hold all servo ports at zero ... the arm shoots up ... as low as possible".
		The board drives its PWM servo ports by itself when it starts; this is the first moment software can answer: all
		four ports to 0 now and again at 0.4 / 1 / 2 s (a board that is still starting misses frames). 0 = S4 arm lowest."""
		def run():
			t0 = time.time()
			for at in (0.0, 0.4, 1.0, 2.0):
				time.sleep(max(0.0, at - (time.time() - t0)))
				try:
					for _ in range(2):
						self.car.set_pwm_servo_all(0, 0, 0, 0)
				except Exception as e:
					self.get_logger().error("servo boot hold: %s" % e)
			self.get_logger().info("servo S1 -> 0, S2 -> 0, S3 -> 0, servo S4 -> 0 (boot hold: %s)" % why)
		threading.Thread(target=run, daemon=True).start()

	def __init__(self, name):
		super().__init__(name)
		global car_type_dic
		self.RA2DE = 180 / pi
		self.car = Rosmaster()
		self._servos_zero("driver start")            # FPMS 2026-11-20: before anything else talks to the board
		self.car.set_car_type(4)
		#get parameter
		self.declare_parameter('car_type', 'X1')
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
		self.declare_parameter('ylinear_limit', 1.0)
		self.ylinear_limit = self.get_parameter('ylinear_limit').get_parameter_value().double_value
		print (self.ylinear_limit)
		self.declare_parameter('angular_limit', 1.0)
		self.angular_limit = self.get_parameter('angular_limit').get_parameter_value().double_value
		print (self.angular_limit)
		self.declare_parameter('nav_use_rotvel', False)
		self.nav_use_rotvel = self.get_parameter('nav_use_rotvel').get_parameter_value().bool_value
		print (self.nav_use_rotvel)

		#create subcriber
		self.sub_cmd_vel = self.create_subscription(Twist,"cmd_vel",self.cmd_vel_callback,1)
		self.sub_RGBLight = self.create_subscription(Int32,"RGBLight",self.RGBLightcallback,100)
		self.sub_BUzzer = self.create_subscription(Bool,"Buzzer",self.Buzzercallback,100)
		# FPMS 2026-11-03: direct, EQUAL motor duties for in-place turns (operator's FPMS turn)
		self.sub_pwm = self.create_subscription(Int32MultiArray,"/fpms/motor_pwm",self.motor_pwm_callback,10)
		self.pwm_mode = False
		# FPMS 2026-11-03: in-place turns use the BOARD'S OWN SPIN (set_car_run 5/6): Int32 speed, + = spin LEFT,
		# - = spin RIGHT, 0 = stop. A 180-deg base turn does not change which way a spin goes.
		self.sub_spin = self.create_subscription(Int32,"/fpms/spin",self.spin_callback,10)
		# FPMS 2026-11-04 WATER REFILL ARM: /servo_sN Int32 angle 0-180 -> the board's PWM servo port N
		# (operator: the arm is on S1, Rover 2's values 0 = down in the water, 130 = all the way up, 90 = carry)
		self.sub_servo = [self.create_subscription(Int32, "/servo_s%d" % k, (lambda k: lambda m: self.servo_callback(k, m))(k), 10) for k in (1, 2, 3, 4)]
		self.spin_mode = False
		self.PWM_MAX = 100   # operator 2026-11-03: allow full power (right turns stall at 85)

		#create publisher
		self.EdiPublisher = self.create_publisher(Float32,"edition",100)
		self.volPublisher = self.create_publisher(Float32,"voltage",100)
		self.staPublisher = self.create_publisher(JointState,"joint_states",100)
		self.velPublisher = self.create_publisher(Twist,"/vel_raw",50)
		# 这里直接发布imu_filter_madgwick功能包订阅的imu topic，之后直接输入到imu_filter_madgwick中进行imu的数据滤波
		self.imuPublisher = self.create_publisher(Imu,"/imu/data_raw",100)
		self.magPublisher = self.create_publisher(MagneticField,"/imu/mag",100)
		# FPMS: expose the board data odom_node consumes (same topics + units
		# as the retired yahboom_node), from Rosmaster_Lib getters.
		self.attPublisher = self.create_publisher(Vector3Stamped,"rover/attitude",50)
		self.encPublisher = self.create_publisher(Int32MultiArray,"rover/encoders",50)
		self.encRawPublisher = self.create_publisher(Int32MultiArray,"rover/encoders_raw",50)   # FPMS: board order M1..M4, raw
		self.rvelPublisher = self.create_publisher(TwistStamped,"rover/velocity",50)

		#create timer
		self.timer = self.create_timer(0.1, self.pub_data)

		#create and init variable
		self.edition = Float32()
		self.edition.data = 1.0
		self.car.create_receive_threading()
		# FPMS 2026-11-05 USB WATCHDOG: reopen the board if its USB device changes (jam at 21:59 UTC = 17,064 dead writes)
		self._ser_id = self._dev_id()
		threading.Thread(target=self._usb_watchdog, daemon=True).start()
		# SAFETY watchdog: stop if /cmd_vel goes stale (dead publisher).
		self.last_cmd = None
		self.CMD_TIMEOUT = 0.6
		# FPMS 2026-11-03 NEW CHASSIS: the wheel base faces the other way to the body (camera/LiDAR/HOME
		# front). LiDAR-measured: vx +0.18 drove 101 mm BACKWARD, turns correct. True = undo it here, once.
		self.BASE_REVERSED = False   # 2026-11-11: +x drove AWAY from the camera+LiDAR (operator + LiDAR test) - base mounted the original way again
	#callback function
	def cmd_vel_callback(self,msg):
        # 小车运动控制，订阅者回调函数
        # Car motion control, subscriber callback function
		if not isinstance(msg, Twist): return
        # 下发线速度和角速度
        # Issue linear vel and angular vel
		vx = msg.linear.x   # FPMS: stock sign is correct (set_car_motion(+vx)=forward); the real bug was ENC_SIGN in odom_node (X1 encoders count opposite).
        #vy = msg.linear.y/1000.0*180.0/3.1416    #Radian system
		vy = msg.linear.y
		angular = msg.angular.z     # wait for change
		if self.BASE_REVERSED:      # FPMS: forward for the BODY is backward for the base (yaw unchanged)
			vx, vy = -vx, -vy
		# self.get_logger().info("vx = {}, vy = {}, angular= {}".format(vx,vy,angular))
		self.car.set_car_motion(vx, vy, angular)
		self.last_cmd = time.time()
        #rospy.loginfo("nav_use_rot:{}".format(self.nav_use_rotvel))
        #print(self.nav_use_rotvel)
	def spin_callback(self,msg):
		if not isinstance(msg, Int32): return
		v = max(-100, min(100, int(msg.data)))
		if v > 0:
			self.car.set_car_run(5, v)       # spin left
		elif v < 0:
			self.car.set_car_run(6, -v)      # spin right
		else:
			self.car.set_car_run(0, 0)       # stop
		self.spin_mode = v != 0
		self.last_cmd = time.time()
	def motor_pwm_callback(self,msg):
		# FPMS TURN (operator 2026-11-03): ONE duty on all four motors, signs by direction (right turn:
		# M1 M2 +, M3 M4 -). BOARD motor order on purpose - a 180-deg base turn does not change which way
		# a pivot goes. Same 0.6 s watchdog as /cmd_vel: no message -> all four duties 0.
		if not isinstance(msg, Int32MultiArray) or len(msg.data) != 4: return
		d = [max(-self.PWM_MAX, min(self.PWM_MAX, int(v))) for v in msg.data]
		self.car.set_motor(d[0], d[1], d[2], d[3])
		self.pwm_mode = any(d)
		self.last_cmd = time.time()
	def servo_callback(self, sid, msg):
		a = max(0, min(180, int(msg.data)))
		for _ in range(2):                    # the board sometimes drops one frame
			self.car.set_pwm_servo(sid, a)
		self.get_logger().info("servo S%d -> %d" % (sid, a))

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
		# SAFETY: no /cmd_vel for CMD_TIMEOUT -> hard stop the motors.
		if self.last_cmd is not None and (time.time() - self.last_cmd) > self.CMD_TIMEOUT:
			if self.spin_mode:
				self.car.set_car_run(0, 0)          # FPMS: a stale spin stops too
				self.spin_mode = False
			if self.pwm_mode:
				self.car.set_motor(0, 0, 0, 0)     # FPMS: a stale PWM turn stops too
				self.pwm_mode = False
			self.car.set_car_motion(0.0, 0.0, 0.0)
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
		
		print ("mag: ",self.car.get_magnetometer_data())		
		edition.data = self.car.get_version()
		battery.data = self.car.get_battery_voltage()
		ax, ay, az = self.car.get_accelerometer_data()
		gx, gy, gz = self.car.get_gyroscope_data()
		mx, my, mz = self.car.get_magnetometer_data()
		mx = mx * 1.0
		my = my * 1.0
		mz = mz * 1.0
		vx, vy, angular = self.car.get_motion_data()
		if self.BASE_REVERSED:      # FPMS: report the BODY's velocity
			vx, vy = -vx, -vy
		
		# 发布陀螺仪的数据
		# Publish gyroscope data
		imu.header.stamp = time_stamp.to_msg()
		imu.header.frame_id = self.imu_link
		imu.linear_acceleration.x = ax
		imu.linear_acceleration.y = ay
		imu.linear_acceleration.z = az
		imu.angular_velocity.x = gx
		imu.angular_velocity.y = gy
		imu.angular_velocity.z = gz

		mag.header.stamp = time_stamp.to_msg()
		mag.header.frame_id = self.imu_link
		mag.magnetic_field.x = mx
		mag.magnetic_field.y = my
		mag.magnetic_field.z = mz
		
		# 将小车当前的线速度和角速度发布出去
		# Publish the current linear vel and angular vel of the car
		twist.linear.x = vx    #velocity in axis 
		twist.linear.y = vy*1000   #steer angle
		#twist.linear.y = vy   #steer angle
		#twist.angular.z = angular
		twist.angular.z = angular    #this is invalued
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
		# FPMS: feed odom_node - fused attitude (rad), raw encoders, chassis vel.
		try:
			_r,_p,_y = self.car.get_imu_attitude_data(ToAngle=False)
			_va = Vector3Stamped(); _va.header.stamp = time_stamp.to_msg()
			_va.vector.x=_r*1.0; _va.vector.y=_p*1.0; _va.vector.z=_y*1.0
			self.attPublisher.publish(_va)
			_e = self.car.get_motor_encoder()
			_me = Int32MultiArray(); _me.data=([-int(_e[3]),-int(_e[2]),-int(_e[1]),-int(_e[0])] if self.BASE_REVERSED else [int(_e[0]),int(_e[1]),int(_e[2]),int(_e[3])])  # FPMS: base turned 180 deg -> body order, body sign
			self.encPublisher.publish(_me)
			_mr = Int32MultiArray(); _mr.data=[int(_e[0]),int(_e[1]),int(_e[2]),int(_e[3])]; self.encRawPublisher.publish(_mr)
			_tv = TwistStamped(); _tv.header.stamp = time_stamp.to_msg()
			_tv.twist.linear.x=vx*1.0; _tv.twist.linear.y=vy*1.0; _tv.twist.angular.z=angular*1.0
			self.rvelPublisher.publish(_tv)
		except Exception as _ex:
			self.get_logger().warn("FPMS sensor pub failed: %s" % _ex)
		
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

		
		
