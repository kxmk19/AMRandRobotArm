#!/usr/bin/python
# -*- coding: UTF-8 -*-
import serial
import struct
import time
import math

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray, Int32, Float64, Bool, Int8
from nav_msgs.msg import Odometry
import tf
import tf.transformations as tft
from geometry_msgs.msg import TransformStamped


# ======================== 低層：RS485 車輛類別 ========================
class car:
    def __init__(self):
        pass

    # 車控_工作區
    def car_init(self, car_distance=0.59, speed_1_every_second_speed=0.008, usb_port="/dev/car"):
        # 初始化驅動器
        self.drive_init(usb_port)

        # 車體參數
        #   車輪直徑 = 0.092 單位:米
        #   (現實 / 虛擬   )線性距離 * 目前輪距
        #   車輪距離 = 前後兩個輪胎中心點的距離 + 左右單位兩個輪胎中心點的距離 單位:米
        #   (虛擬 / 現實  )角度 * 目前 car_distance
        self.car_distance = car_distance

        # 速度1每秒的速度 = (pi * 車輪直徑 / 一圈的脈衝數) * 速度1每秒的脈衝數
        self.speed_1_every_second_speed = speed_1_every_second_speed

    def car_diff_wheel_set_speed(self, linear_x, angular_z):
        """差速輪速度換算並執行 速度(線性速度,轉速度) 單位: m/s, rad/s"""
        # 差速輪的速度計算
        left_speed = linear_x - (self.car_distance / 2.0) * angular_z
        right_speed = linear_x + (self.car_distance / 2.0) * angular_z

        # 寫入驅動器：換算成對應的速度等級
        self.set_drive_speed(
            int(left_speed / self.speed_1_every_second_speed),
            int(right_speed / self.speed_1_every_second_speed),
        )

    # --------- 驅動器_工作區 ---------
    def drive_init(self, usb_port):
        """驅動器初始化"""
        self.Drive = serial.Serial(
            port=usb_port,
            baudrate=115200,
            timeout=0.1,
        )
        self.if_rs485_sending = False

    def set_drive_speed(self, left_speed, right_speed):
        """設定驅動器速度，單位為驅動器速度刻度（整數）"""
        left_speed = int(left_speed)
        right_speed = int(right_speed)
        rospy.logdebug(f"Setting drive speeds: Left={left_speed}, Right={right_speed}")

        # 等待其他傳輸結束
        while getattr(self, "if_rs485_sending", False):
            time.sleep(0.001)
        self.if_rs485_sending = True

        # Multi-Drive 開頭碼
        start_code = 0x0065
        number_of_devices = 0x02

        frame = struct.pack(">H B", start_code, number_of_devices)

        # 左輪
        drive_id = 0x01
        null_msg = 0x0000

        if left_speed == 0:
            function_code = 0x04
        else:
            function_code = 0x0A

        exe_speed = struct.pack(">h", left_speed)
        frame += struct.pack(">B B H", drive_id, function_code, null_msg) + exe_speed

        # 右輪
        if right_speed == 0:
            function_code = 0x04
        else:
            function_code = 0x0A

        exe_speed = struct.pack(">h", right_speed)
        frame += struct.pack(">B B H", drive_id + 1, function_code, null_msg) + exe_speed

        # CRC
        full_packet = frame + self.calc_crc(frame)
        rospy.logdebug(f"Sending: {full_packet.hex()}")
        self.Drive.write(full_packet)

        self.if_rs485_sending = False

    def calc_crc(self, data: bytes) -> bytes:
        """計算 CRC-16"""
        crc = 0xFFFF
        for b in data:
            crc ^= b
            for _ in range(8):
                if crc & 0x0001:
                    crc >>= 1
                    crc ^= 0xA001
                else:
                    crc >>= 1
        return struct.pack("<H", crc)  # CRC 是 little-endian

    def close(self):
        """關閉驅動器連接"""
        try:
            self.set_drive_speed(0, 0)
            time.sleep(0.1)
        except Exception as e:
            rospy.logwarn(f"close() set_drive_speed error: {e}")
        try:
            self.Drive.close()
        except Exception as e:
            rospy.logwarn(f"close() serial close error: {e}")

    def get_position(self):
        """讀取左右輪 encoder 位置，回傳 (left, right) 或 None"""
        while getattr(self, "if_rs485_sending", False):
            time.sleep(0.001)
        self.if_rs485_sending = True

        start_code = 0x0041      # Multi-Drive Lite 開頭碼
        number_of_devices = 0x01
        function_code = 0x63     # 讀取多個暫存器
        null_msg = 0x0000
        read_command = 0x0003

        # 左輪
        drive_id = 0x01
        frame = struct.pack(">H B B B H H",
                            start_code, number_of_devices,
                            drive_id, function_code,
                            null_msg, read_command)
        full_packet = frame + self.calc_crc(frame)
        rospy.logdebug(f"Sending (L): {full_packet.hex()}")
        self.Drive.write(full_packet)

        response = self.Drive.read(10)
        rospy.logdebug(f"Received (L): {response.hex()}")
        left_pos = None
        if len(response) == 10:
            position_high = response[6]
            position_low = response[7]
            left_pos = (position_high << 8) | position_low

        # 右輪
        drive_id_r = drive_id + 1
        frame = struct.pack(">H B B B H H",
                            start_code, number_of_devices,
                            drive_id_r, function_code,
                            null_msg, read_command)
        full_packet = frame + self.calc_crc(frame)
        rospy.logdebug(f"Sending (R): {full_packet.hex()}")
        self.Drive.write(full_packet)

        time.sleep(0.01)
        response = self.Drive.read(10)
        rospy.logdebug(f"Received (R): {response.hex()}")
        right_pos = None
        if len(response) == 10:
            position_high = response[6]
            position_low = response[7]
            right_pos = (position_high << 8) | position_low

        self.if_rs485_sending = False

        if left_pos is not None and right_pos is not None:
            return left_pos, right_pos
        return None

    def reset_position(self):
        """重置 encoder 位置"""
        while getattr(self, "if_rs485_sending", False):
            time.sleep(0.001)
        self.if_rs485_sending = True

        start_code = 0x0065
        number_of_devices = 0x02
        slave_id = 0x01
        function_code = 0x0E
        null_msg = 0x0000
        reset_value = 0x0000

        frame = struct.pack(">H B", start_code, number_of_devices)
        frame += struct.pack(">B B H H", slave_id, function_code, null_msg, reset_value)
        frame += struct.pack(">B B H H", slave_id + 1, function_code, null_msg, reset_value)

        full_packet = frame + self.calc_crc(frame)
        rospy.logdebug(f"Sending reset: {full_packet.hex()}")
        self.Drive.write(full_packet)

        self.if_rs485_sending = False


# ============== 高階控制層：接收 PID、停止、中斷、對齊、parking ==============

class ros1_car_control:
    """
    高階車輛控制：
    - 接收 PID 輸出 (pid_topic)
    - 啟動/停止 (pid_enable, stop_end)
    - 外部中斷 (interrupt_motion)
    - 對齊模式 (is_aligning)
    - 前後方向 (init_dir)
    - 減速 parking (start_park)
    最終以 LV/RV 形式呼叫 car.set_drive_speed()。
    """

    def __init__(self, car_obj):
        self.car = car_obj

        # ---- 狀態 ----
        self.armed = False
        self.stop_flag = False
        self.interrupt_flag = False
        self.is_aligning = False
        # self.dir = 1
        self.parkflag = False
        self.stop_count = 0

        self.linear_base = -300.0        # 巡航速度基準（LV/RV 單位）
        self.speed_factor = 1.0
        self.slow_ratio = 1.0 / 3.0
        self.decay_rate = 0.05
        self.omega_V = 0.0               # 由 PID 輸出轉成的「轉向修正量」

        # ---- ROS ----
        self.pub_car_data = rospy.Publisher("car_data", Int32MultiArray, queue_size=10)

        rospy.Subscriber("pid_enable", Bool, self.arm_callback, tcp_nodelay=True)
        rospy.Subscriber("pid_topic", Float64, self.pid_callback, tcp_nodelay=True)
        rospy.Subscriber("stop_end", Bool, self.stop_callback, tcp_nodelay=True)
        rospy.Subscriber("interrupt_motion", Bool, self.interrupt_callback, tcp_nodelay=True)
        rospy.Subscriber("is_aligning", Bool, self.align_callback, tcp_nodelay=True)
        # rospy.Subscriber("init_dir", Int8, self.dir_callback, tcp_nodelay=True)
        rospy.Subscriber("start_park", Bool, self.park_callback, tcp_nodelay=True)

        rospy.Timer(rospy.Duration(1.0 / 50.0), self.control_tick)  # 50 Hz 控制迴圈

    # ------------------- 回呼 -------------------
    def arm_callback(self, msg: Bool):
        if msg.data:
            self.armed = True
            self.stop_flag = False
            self.parkflag = False
            rospy.loginfo("PID control armed")

    def pid_callback(self, msg: Float64):
        """
        將 PID topic 的輸出轉成轉向修正量
        這裡假設 PID 直接輸出「轉向速度刻度」，可以依需求加上增益/飽和。
        """
        raw = float(msg.data)

        # 增益
        K_pid = 1.0
        val = K_pid * raw

        # 飽和限制，避免命令過大
        MAX_OMEGA = 500.0
        val = max(-MAX_OMEGA, min(MAX_OMEGA, val))

        self.omega_V = val

    def stop_callback(self, msg: Bool):
        if msg.data:
            self.stop_flag = True
            self.stop_count += 1
            rospy.loginfo("Stop flag set, stopping car.")
            self.car.set_drive_speed(0, 0)

    def interrupt_callback(self, msg: Bool):
        self.interrupt_flag = bool(msg.data)
        if self.interrupt_flag:
            rospy.logwarn("Interrupt motion triggered, stopping car.")
            self.car.set_drive_speed(0, 0)

    def align_callback(self, msg: Bool):
        self.is_aligning = bool(msg.data)
        rospy.loginfo(f"is_aligning: {self.is_aligning}")

    # def dir_callback(self, msg: Int8):
    #     self.dir = 1 if msg.data >= 0 else -1
    #     rospy.loginfo(f"Direction set to: {self.dir}")

    def park_callback(self, msg: Bool):
        self.parkflag = bool(msg.data)
        rospy.loginfo(f"Park flag: {self.parkflag}")

    # ------------------ 控制邏輯（最終輸出速度） ------------------
    def control_tick(self, event):
        # gate：沒有 arm 不執行
        if not self.armed:
            return

        # 最高優先：外部中斷
        if self.interrupt_flag:
            self.car.set_drive_speed(0, 0)
            return

        # 次優先：stop_flag
        if self.stop_flag:
            self.car.set_drive_speed(0, 0)
            return

        # 對齊模式：原地旋轉
        if self.is_aligning:
            K_align = 2.0
            LV = int(K_align * self.omega_V)
            RV = int(-K_align * self.omega_V)
            self.car.set_drive_speed(LV, RV)
            rospy.loginfo_throttle(0.5, f"[ALIGN] LV={LV}, RV={RV}")
            return

        # 巡航模式
        linear_V = self.linear_base
        omega_V = self.omega_V

        # parking 時漸進減速
        if self.parkflag:
            self.speed_factor = max(self.slow_ratio, self.speed_factor - self.decay_rate)
        else:
            self.speed_factor = 1.0

        linear_V *= self.speed_factor
        omega_V *= self.speed_factor

        # 前後方向
        # if self.dir < 0:
        #     linear_V = -linear_V

        # 轉向混合：線速度 + 轉向修正量
        K_steer = 2.0
        LV = int(linear_V + K_steer * omega_V)
        RV = int(linear_V - K_steer * omega_V)

        self.car.set_drive_speed(LV, RV)
        rospy.loginfo_throttle(0.2, f"[CRUISE] LV={LV}, RV={RV}, park={self.parkflag}, stop={self.stop_flag}")


# ======================== ROS1 車控節點（odometry + /cmd_vel） ========================

class ros1_car:
    def __init__(self):
        # 初始化 ROS Node
        rospy.init_node("ros1_car_node")

        # 讀取參數
        self.car_distance = rospy.get_param("~car_distance", 0.59)
        self.speed_1_every_second_speed = rospy.get_param("~speed_1_every_second_speed", 0.008)
        self.car_mode = rospy.get_param("~car_mode", "diff")       # diff or mecanum
        self.usb_port = rospy.get_param("~usb_port", "/dev/ttyUSB1")
        self.odom_hz = rospy.get_param("~odom_up_hz", 10)
        self.use_cmd_vel_drive = rospy.get_param("~use_cmd_vel_drive", False)  # 是否用 /cmd_vel 直接驅動馬達

        rospy.loginfo(f"car_distance: {self.car_distance}")
        rospy.loginfo(f"speed_1_every_second_speed: {self.speed_1_every_second_speed}")
        rospy.loginfo(f"usb_port: {self.usb_port}")
        rospy.loginfo(f"odom_hz: {self.odom_hz}")
        rospy.loginfo(f"car_mode: {self.car_mode}")
        rospy.loginfo(f"use_cmd_vel_drive: {self.use_cmd_vel_drive}")

        # 車輛初始化
        self.car = car()
        self.car.car_init(
            car_distance=self.car_distance,
            speed_1_every_second_speed=self.speed_1_every_second_speed,
            usb_port=self.usb_port,
        )

        # 高階控制層（PID / 停止 / 中斷 / 對齊 / parking）
        self.controller = ros1_car_control(self.car)

        # ROS 通訊
        self.cmd_vel_sub = rospy.Subscriber("/cmd_vel", Twist, self.cmd_vel_callback)
        self.odom_pub = rospy.Publisher("/odom", Odometry, queue_size=10)
        self.pos_pub = rospy.Publisher("/wheel_position", Int32MultiArray, queue_size=10)
        self.odom_broadcaster = tf.TransformBroadcaster()

        # odom 變數
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0

        self.last_time = rospy.Time.now()
        self.if_set_speed = False

    # -------------------------------------------------
    def cmd_vel_callback(self, msg: Twist):
        self.linear_x = msg.linear.x
        self.linear_y = msg.linear.y
        self.angular_z = msg.angular.z
        self.if_set_speed = True

    # -------------------------------------------------
    def run(self):
        rate = rospy.Rate(self.odom_hz)

        while not rospy.is_shutdown():
            # 讀取輪子位置並發布
            pos = None
            try:
                pos = self.car.get_position()
            except Exception as e:
                rospy.logwarn_throttle(1.0, f"get_position error: {e}")

            if pos is not None:
                left_pos, right_pos = pos
                pos_msg = Int32MultiArray()
                pos_msg.data = [left_pos, right_pos]
                self.pos_pub.publish(pos_msg)

            current_time = rospy.Time.now()
            dt = (current_time - self.last_time).to_sec()
            if dt <= 0.0:
                dt = 1.0 / float(self.odom_hz)

            # --- Diff 車完整弧線積分（使用 /cmd_vel 上的 v, w） ---
            v = self.linear_x
            w = self.angular_z

            if abs(w) < 1e-6:
                # 幾乎直線
                delta_x = v * math.cos(self.theta) * dt
                delta_y = v * math.sin(self.theta) * dt
                delta_th = 0.0
            else:
                delta_th = w * dt
                radius = v / w
                delta_x = radius * (math.sin(self.theta + delta_th) - math.sin(self.theta))
                delta_y = -radius * (math.cos(self.theta + delta_th) - math.cos(self.theta))

            # 更新位姿
            self.x += delta_x
            self.y += delta_y
            self.theta += delta_th
            # theta 正規化到 [-pi, pi]
            self.theta = (self.theta + math.pi) % (2.0 * math.pi) - math.pi

            # TF transform
            quat = tft.quaternion_from_euler(0, 0, self.theta)
            # self.odom_broadcaster.sendTransform(
            #     (self.x, self.y, 0.0),
            #     quat,
            #     current_time,
            #     "base_link",
            #     "odom",
            # )

            # Odometry 發布
            odom = Odometry()
            odom.header.stamp = current_time
            odom.header.frame_id = "odom"
            odom.child_frame_id = "base_link"

            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.position.z = 0.0

            odom.pose.pose.orientation.x = quat[0]
            odom.pose.pose.orientation.y = quat[1]
            odom.pose.pose.orientation.z = quat[2]
            odom.pose.pose.orientation.w = quat[3]

            odom.twist.twist.linear.x = self.linear_x
            odom.twist.twist.linear.y = self.linear_y
            odom.twist.twist.angular.z = self.angular_z

            self.odom_pub.publish(odom)

            # 如果需要，亦可讓 /cmd_vel 直接驅動馬達（與 PID 控制並存時要小心）
            if self.use_cmd_vel_drive and self.if_set_speed:
                try:
                    self.car.car_diff_wheel_set_speed(self.linear_x, self.angular_z)
                except Exception as e:
                    rospy.logwarn_throttle(1.0, f"car_diff_wheel_set_speed error: {e}")
                self.if_set_speed = False

            self.last_time = current_time
            rate.sleep()


# ======================= Main =======================
if __name__ == "__main__":
    node = ros1_car()
    try:
        node.run()
    except rospy.ROSInterruptException:
        pass
    finally:
        try:
            node.car.close()
        except Exception:
            pass
