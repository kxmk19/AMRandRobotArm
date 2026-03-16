#!/usr/bin/python
# -*- coding: UTF-8 -*-
import serial
import json
import time
import threading
import rospy
from std_msgs.msg import Int32MultiArray, Int32, Float64, Bool


stop_count = 0 
class control_command:
    def __init__(self):
        self.stop_flag = False
        self.arm_received = False
        self.interrupt_flag = False
        self.is_aligning = True
        self.stop_count = 0         # 記錄停止次數
        self.linear_V = 0           # 線速度
        self.omega_V = 0            # 角速度
        self.if_run = True          # 控制串口讀取執行緒的執行狀態      
        self.arduino_serial_init()  # 初始化 Arduino 串口通訊
        self.amr_control()             # 初始化 ROS 節點
        self.if_run = False         # # 停止串口讀取執行緒（通常是程式結束時）
        
        
        

    # arduino_通訊_工作區
    def arduino_serial_init(self):  # 初始化串口
        self.arduino = serial.Serial("/dev/ttyACM0", 115200 ,timeout=0.5)
        time.sleep(3)       # 等待 Arduino 準備
        exe_arduino_car_read = threading.Thread(target=self.arduino_serial_read_pos)
        exe_arduino_car_read.start()

    def arduino_serial_read_pos(self):
        self.pos_data = [1001, 1001]
        while self.if_run:
            data = self.arduino.readline().decode('utf-8').strip()
            if data:
                try:
                    json_data = json.loads(data)
                    if "lp" in json_data:
                        self.pos_data[0] = int(json_data["lp"])
                    if "rp" in json_data:
                        self.pos_data[1] = int(json_data["rp"])
                    if self.pos_data[0] != 1001 and self.pos_data[1] != 1001:
                        msg = Int32MultiArray(data=self.pos_data)
                        self.pub_car_data.publish(msg)
                        self.pos_data = [1001, 1001]
                except ValueError as e:
                    print(f"接收錯誤: {e}, data: {data}")

    def arduino_serial_drive_speed_cmd(self,left_speed,right_speed):    # 包裝速度指令
        data_dis = {
            "ls": left_speed,  # 左輪速度
            "rs": right_speed  # 右輪速度
        }
        self.arduino.write((str(data_dis) + "\r\n").encode('utf-8')) # 發送指令並添加換行符
        
    def arm_callback(self, msg):
        if msg.data:
           self.arm_received = True
           self.stop_flag = False
           rospy.loginfo("arm message received, start moving!")

    def aligning_callback(self, msg):
        self.is_aligning = msg.data
        rospy.loginfo(f"is_aligning:{self.is_aligning}")

    def interruptCallback(self, msg):
        self.interrupt_flag = msg.data

    def get_and_start(self, data):
        #rospy.loginfo('Hello i start') 
        #改成接收到手臂資訊才啟動？
        ##0217add
        if self.arm_received:
            rospy.loginfo("yaaaaaaaaa")
        else:
            rospy.loginfo("noooooooo")
            return
        
        # if not self.stop_flag:
        #     self.linear_V = -300      # 固定線速度 (可以根據需求調整)
        #     self.omega_V = data.data    # 接收 ROS topic 中的角速度值 (float)
        #     #LV = int(self.linear_V + self.omega_V)  # 左輪速度 (取整數)
        #     #RV = int(self.linear_V - self.omega_V)  # 右輪速度 (取整數)
        #     LV = int(self.linear_V + self.omega_V + self.omega_V)  # 左輪速度 (取整數)
        #     RV = int(self.linear_V - self.omega_V - self.omega_V)  # 右輪速度 (取整數)
        #     self.arduino_serial_drive_speed_cmd(LV, RV)
        #     print(f"LV: {LV}, RV: {RV}")

        if self.is_aligning:
            self.linear_V = 0
            self.omega_V = data.data
            LV = int(self.linear_V + self.omega_V + self.omega_V)  # 左輪速度 (取整數)
            RV = int(self.linear_V - self.omega_V - self.omega_V)  # 右輪速度 (取整數)
            self.arduino_serial_drive_speed_cmd(LV, RV)
        elif self.interrupt_flag:
            self.linear_V = 0
            self.omega_V = 0
            self.arduino_serial_drive_speed_cmd(0, 0)
        else:
            self.linear_V = -300      # 固定線速度 (可以根據需求調整)
            self.omega_V = data.data    # 接收 ROS topic 中的角速度值 (float)
            LV = int(self.linear_V + self.omega_V + self.omega_V)  # 左輪速度 (取整數)
            RV = int(self.linear_V - self.omega_V - self.omega_V)  # 右輪速度 (取整數)
            self.arduino_serial_drive_speed_cmd(LV, RV)
            print(f"LV: {LV}, RV: {RV}")
        
        
    def get_and_stop(self, data):
        rospy.loginfo('Hello i stop') 
        if data.data:  # 若訊息為真則停車
            self.stop_flag = True
            self.stop_count += 1
            self.linear_V = 0
            self.omega_V = 0
        self.arduino_serial_drive_speed_cmd(0, 0)



    def amr_control(self):
        rospy.init_node('amr_control') 
        rospy.loginfo('Hello amr') 
        rospy.Subscriber('arm_received', Bool, self.arm_callback)
        rospy.Subscriber('pid_topic', Float64, self.get_and_start) 
        rospy.Subscriber('stop_end', Bool, self.get_and_stop)
        rospy.Subscriber('interrupt_motion', Bool, self.interruptCallback)
        rospy.Subscriber('is_aligning', Bool, self.aligning_callback)
        
        rospy.spin()  # 開始 ROS 事件處理迴圈

if __name__ == '__main__':
    AMR = control_command()
   
