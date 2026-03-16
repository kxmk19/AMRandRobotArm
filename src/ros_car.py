
#!/usr/bin/python
# -*- coding: UTF-8 -*-
import serial
import struct
import time
import math
class car:
    def __init__(self):
        pass
    # 車控_工作區
    def car_init(self , car_distance = 0.59  ,speed_1_every_second_speed = 0.008 ,usb_port = "/dev/car"):
        self.drive_init(usb_port)   # 初始化驅動器
        # 車體參數
        #   車輪直徑 = 0.092 單位:米
        #   (現實 / 虛擬   )線性距離 * 目前輪距
        #   車輪距離 = 前後兩個輪胎中心點的距離 + 左右單位兩個輪胎中心點的距離 單位:米
        #       車子轉過頭爲數值調小 反之
        #   (虛擬 / 現實  )角度 * 目前car_distance
        self.car_distance = car_distance
        # --------
        


        # 速度1每秒的速度 = (pi * 車輪直徑 / 一圈的脈衝數) * 速度1每秒的脈衝數
        self.speed_1_every_second_speed = speed_1_every_second_speed
    def car_diff_wheel_set_speed(self, linear_x, angular_z):    # 差速輪速度換算並執行 速度(線性速度,轉速度)
        # 差速輪的速度計算
        left_speed = linear_x - (self.car_distance / 2) * angular_z
        right_speed = linear_x + (self.car_distance / 2) * angular_z
        #for i in range(2):
            #print(f"Wheel {i + 1} speed: {speed_list[i]}")
        # ---------------
        # 寫入驅動器
        self.set_drive_speed(int(left_speed / self.speed_1_every_second_speed ) ,int(right_speed / self.speed_1_every_second_speed ))
        #print(f"Left wheel speed: {int(left_speed / self.speed_1_every_second_speed )}, Right wheel speed: {int(right_speed / self.speed_1_every_second_speed )}")
        #print("-----------------------------------")
        # ---------------

    # ---------
    # 驅動器_工作區
    def drive_init(self,usb_port):   # 驅動器初始化
        self.Drive = serial.Serial(
            port=usb_port,            
            baudrate=115200,
            timeout=0.1
        )
        self.if_rs485_sending = False
    
    def set_drive_speed(self, left_speed , right_speed):   # 設定驅動器速度 (驅動器ID, 執行的速度)
        print(f"Setting drive speeds: Left={left_speed}, Right={right_speed}")
        # 等待其他傳輸結束_開始
        while self.if_rs485_sending:
            time.sleep(0.01)
        self.if_rs485_sending = True
        # 等待其他傳輸結束_結束
        # 放入訊息開頭_開始
        start_code = 0x0065      # Multi-Drive開頭碼
        Number_of_devices = 0x02      # 寫單一暫存器
        
        frame = struct.pack('>H B', start_code, Number_of_devices )
        # 放入訊息開頭_結束
        # 放入速度_開始
        drive_id = 0x01         # 從站ID
        function_code = 0x04    # 功能
        null_msg = 0x0000          # 空資料
        exe_speed = 0x0000      # 執行速度
        #   左輪速度_開始
        if left_speed == 0:
            function_code = 0x04    # 功能
        else:
            function_code = 0x0A
        exe_speed = struct.pack('>h', left_speed)
        frame += struct.pack('>B B H', drive_id, function_code, null_msg ) + exe_speed
        #   左輪速度_結束
        #   右輪速度_開始
        if right_speed == 0:
            function_code = 0x04    # 功能
        else:
            function_code = 0x0A
        exe_speed = struct.pack('>h', right_speed)
        frame += struct.pack('>B B H', drive_id + 1, function_code, null_msg ) + exe_speed
        # 放入速度_結束
        # 加上 CRC
        full_packet = frame + self.calc_crc(frame)
        print(f"Sending: {full_packet.hex()}")
        self.Drive.write(full_packet)
        # 接收回應（寫單一暫存器通常回傳同樣的資料）
        #response = self.Drive.read(8)
        #print(f"Received: {response.hex()}")
        # '''
        self.if_rs485_sending = False
    def calc_crc(self, data: bytes) -> bytes:   # 計算 CRC-16
        crc = 0xFFFF
        for b in data:
            crc ^= b
            for _ in range(8):
                if crc & 0x0001:
                    crc >>= 1
                    crc ^= 0xA001
                else:
                    crc >>= 1
        return struct.pack('<H', crc)  # CRC 是 little-endian
    def close(self):   # 關閉驅動器連接
        self.set_drive_speed(0, 0)  # 停止
        time.sleep(0.1)

        self.Drive.close()
    
            
    def get_position(self):   # 讀取位置 (驅動器ID)
        # 等待其他傳輸結束_開始
        while self.if_rs485_sending:
            time.sleep(0.01)
        self.if_rs485_sending = True
        # 等待其他傳輸結束_結束
        # 讀取指令 : 0x00,0x41,0x02,0x01,0x63,0x00,0x00,0x00,0x03, 0x02,0x63,0x00,0x00,0x00,0x03,
        # 放入訊息開頭_開始
        start_code = 0x0041      # Multi-Drive Lite開頭碼
        Number_of_devices = 0x01      # 寫單一暫存器
        # 放入訊息開頭_結束
        # 放入讀取位置命令_開始
        #   左輪讀取位置_開始
        drive_id = 0x01         # 從站ID
        function_code = 0x63      # 讀取多個暫存器
        null_msg = 0x0000          # 空資料
        read_command = 0x0003   # 讀取命令
        frame = struct.pack('>H B B B H H', start_code, Number_of_devices ,drive_id, function_code, null_msg , read_command)
        #       crc校驗並發布_開始
        full_packet = frame + self.calc_crc(frame)
        print(f"Sending: {full_packet.hex()}")
        self.Drive.write(full_packet)
        #       crc校驗並發布_結束
        response = self.Drive.read(10)   # 接收回應
        print("Received:", response.hex())
        left_Position = None
        if len(response) == 10:
            # 解碼回應資料
            position_high = response[6]
            position_low = response[7]
            position = (position_high << 8) | position_low
            print("left_Position:", position)
            left_Position = position
        #   左輪讀取位置_結束
        #   右輪讀取位置_開始
        frame = struct.pack('>H B B B H H', start_code, Number_of_devices ,drive_id+1, function_code, null_msg , read_command)
        #       crc校驗並發布_開始
        full_packet = frame + self.calc_crc(frame)
        print(f"Sending: {full_packet.hex()}")
        self.Drive.write(full_packet)
        #       crc校驗並發布_結束
        time.sleep(0.01)
        response = self.Drive.read(10)   # 接收回應
        print("Received:", response.hex())
        right_Position = None
        if len(response) == 10:
            # 解碼回應資料
            position_high = response[6]
            position_low = response[7]
            position = (position_high << 8) | position_low
            print("right_Position:", position)
            right_Position = position
        #   右輪讀取位置_結束
        # 放入讀取位置命令_結束        
        self.if_rs485_sending = False
        if left_Position is not None and right_Position is not None:
            return left_Position, right_Position
        return None
    def reset_position(self):   # 重置位置 (驅動器ID)
        # 等待其他傳輸結束_開始
        while self.if_rs485_sending:
            time.sleep(0.01)
        self.if_rs485_sending = True
        # 等待其他傳輸結束_結束
        # 重置指令 : 0x00,0x65,0x02,0x01,0x0E,0x00,0x00,0x00,0x00,0x02,0x0E,0x00,0x00,0x00,0x00,0x00,0x00
        # 放入訊息開頭_開始
        start_code = 0x0065      # Multi-Drive開頭碼
        Number_of_devices = 0x02      # 寫單一暫存器
        # 放入訊息開頭_結束
        # 放入重置位置命令_開始
        slave_id = 0x01         # 從站ID
        function_code = 0x0E    # 功能
        null_msg = 0x0000          # 空資料
        reset_value = 0x0000      # 重置值
        frame = struct.pack('>H B', start_code, Number_of_devices )
        frame += struct.pack('>B B H H', slave_id, function_code, null_msg , reset_value)
        frame += struct.pack('>B B H H', slave_id + 1, function_code, null_msg , reset_value)
        # 放入重置位置命令_結束
        # 加上 CRC
        full_packet = frame + self.calc_crc(frame)
        #print(f"Sending: {full_packet.hex()}")
        self.Drive.write(full_packet)
        self.if_rs485_sending = False
    # ------------
    def Drive_write(self,data):#顯示訊息
        print("發送訊息:",data.hex())
    def Drive_read(self,size):#模仿接收訊息
        id = input("輸入接收ID:")
        pos_vlue = input("輸入位置值:")
        frame = struct.pack('>B H H H', int(id), 0x4200, 0x0000 , int(pos_vlue))
        full_packet = frame + self.calc_crc(frame)
        print("接收訊息:",full_packet.hex())
        return full_packet
# ================= ROS1 車控節點 =====================


import rospy
import math
import time
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
import tf
import tf.transformations as tft
from geometry_msgs.msg import TransformStamped

# --- 你的原本 car 類別（完全不動） ---
# 建議直接把你原本的 car 類別貼在這裡
# -------------------------------------

# ====== 貼你的 car 類別開始 ======
# (你的 car 類別原封不動貼在這邊)
# ====== 貼你的 car 類別結束 ======


# ================= ROS1 車控節點 =====================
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

        rospy.loginfo("car_distance: %s" % self.car_distance)
        rospy.loginfo("speed_1_every_second_speed: %s" % self.speed_1_every_second_speed)
        rospy.loginfo("usb_port: %s" % self.usb_port)
        rospy.loginfo("odom_hz: %s" % self.odom_hz)
        rospy.loginfo("car_mode: %s" % self.car_mode)

        # 車輛初始化
        self.car = car()
        self.car.car_init(
            car_distance=self.car_distance,
            speed_1_every_second_speed=self.speed_1_every_second_speed,
            usb_port=self.usb_port
        )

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
    def cmd_vel_callback(self, msg):
        self.linear_x = msg.linear.x
        self.linear_y = msg.linear.y
        self.angular_z = msg.angular.z
        self.if_set_speed = True


    # -------------------------------------------------
    def run(self):

        rate = rospy.Rate(self.odom_hz)

        while not rospy.is_shutdown():
            pos = self.car.get_position()  # 可選：讀取輪子位置
            if pos is not None:
                left_pos, right_pos = pos
                # pub_pos
                pos_msg = Int32MultiArray()
                pos_msg.data = [left_pos, right_pos]
                self.pos_pub.publish(pos_msg)
            current_time = rospy.Time.now()
            dt = (current_time - self.last_time).to_sec()
            if dt <= 0.0:
                dt = 1.0 / self.odom_hz

            # Diff 或 Mecanum 車 odometry 積分
            
            # Diff 車完整弧線積分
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
            self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi

            # TF transform
            quat = tft.quaternion_from_euler(0, 0, self.theta)
            self.odom_broadcaster.sendTransform(
                (self.x, self.y, 0.0),
                quat,
                current_time,
                "base_link",
                "odom"
            )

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

            # 設定車速
            if self.if_set_speed:
                
                self.car.car_diff_wheel_set_speed(
                    self.linear_x, self.angular_z
                )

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
        node.car.close()
