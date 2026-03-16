#!/usr/bin/python
# -*- coding: UTF-8 -*-
import serial, json, time, threading, rospy
from std_msgs.msg import Int32MultiArray, Int32, Float64, Bool,Int8

class control_command:
    def __init__(self):
        # --- 狀態變數 ---
        self.stop_flag = False
        self.arm_received = False
        self.interrupt_flag = False
        # self.is_aligning = True
        self.is_aligning = False
        self.stop_count = 0
        self.linear_V = 0
        self.omega_V = 0.0          # 最新角速度指令（由回呼更新）
        self.linear_base = -300     # 你原本的巡航線速
        self.if_run = True          # 串口讀取執行緒旗標
        self.pos_data = [1001, 1001]
        self.dir=-1
        self.parkflag = False
        self.speed_factor = 1.0
        self.slow_ratio = 1.0/3.0
        self.decay_rate = 0.1

        # --- ROS 初始化 ---
        self.amr_control()          # 先建 node / pub / sub

        # --- 串口初始化（放在 pub 建好之後）---
        self.arduino_serial_init()

        rospy.spin()

    # ================= 串口 =================
    def arduino_serial_init(self):
        self.arduino = serial.Serial("/dev/ttyACM0", 115200, timeout=0.5)
        time.sleep(3)
        t = threading.Thread(target=self.arduino_serial_read_pos, daemon=True)
        t.start()

    def arduino_serial_read_pos(self):
        while self.if_run and not rospy.is_shutdown():
            try:
                data = self.arduino.readline().decode('utf-8').strip()
                if not data:
                    continue
                json_data = json.loads(data)
                if "lp" in json_data:
                    self.pos_data[0] = int(json_data["lp"])
                if "rp" in json_data:
                    self.pos_data[1] = int(json_data["rp"])
                if self.pos_data[0] != 1001 and self.pos_data[1] != 1001:
                    self.pub_car_data.publish(Int32MultiArray(data=self.pos_data))
                    self.pos_data = [1001, 1001]
            except ValueError as e:
                rospy.logwarn_throttle(1.0, f"接收錯誤: {e}")
            except Exception as e:
                rospy.logerr_throttle(1.0, f"串口讀取錯誤: {e}")

    def arduino_serial_drive_speed_cmd(self, left_speed, right_speed):
        # 可酌量加上飽和限制，避免超過馬達上限
        # left_speed = max(min(left_speed, 1000), -1000)
        # right_speed = max(min(right_speed, 1000), -1000)
        payload = {"ls": int(left_speed), "rs": int(right_speed)}
        try:
            self.arduino.write((str(payload) + "\r\n").encode('utf-8'))
        except Exception as e:
            rospy.logerr_throttle(1.0, f"串口寫入錯誤: {e}")

    # ================= 回呼（只更新狀態） =================
    def arm_callback(self, msg: Bool):
        if msg.data:
            self.arm_received = True
            self.stop_flag = False
            rospy.loginfo("arm message received, start moving!")

    def aligning_callback(self, msg: Bool):
        self.is_aligning = bool(msg.data)
        rospy.loginfo(f"is_aligning: {self.is_aligning}")

    def interruptCallback(self, msg: Bool):
        self.interrupt_flag = bool(msg.data)
        if self.interrupt_flag:
            # 立刻停一次，提升體感
            self.arduino_serial_drive_speed_cmd(0, 0)
        
    def initDirCallback(self, msg: Int8):
        self.dir = 1 if msg.data >= 0 else -1


    def get_and_start(self, data: Float64):
        # 不直接下命令，只更新最新角速度
        self.omega_V = float(data.data)
    
    def parkCallback(self, msg: Bool):
        self.parkflag = bool(msg.data)

    def get_and_stop(self, data: Bool):
        if data.data:
            self.stop_flag = True
            self.stop_count += 1
            self.linear_V = 0
            self.omega_V = 0.0
            self.arduino_serial_drive_speed_cmd(0, 0)

    # ================= 週期性控制（唯一下命令的地方） =================
    def control_tick(self, event):
        # gate：沒收到 arm 訊息就不動
        if not self.arm_received:
            return

        # 1) 最高優先：外部中斷
        if self.interrupt_flag:
            self.arduino_serial_drive_speed_cmd(0, 0)
            return

        # 2) 次要：stop_flag
        if self.stop_flag:
            self.arduino_serial_drive_speed_cmd(0, 0)
            return

        # 3) 對齊模式：原地旋轉
        if self.is_aligning:
            linear_V = 0
            omega_V = self.omega_V
            LV = int(linear_V + omega_V + omega_V)
            RV = int(linear_V - omega_V - omega_V)
            self.arduino_serial_drive_speed_cmd(LV, RV)

        
        else:
            # 4) 巡航
            # if self.dir<0:
            #     linear_V = -self.linear_base
            #     omega_V = self.omega_V
            #     LV = int(linear_V + omega_V + omega_V)
            #     RV = int(linear_V - omega_V - omega_V)
            #     self.arduino_serial_drive_speed_cmd(LV, RV)
            # else:
            #     linear_V = self.linear_base
            #     omega_V = self.omega_V
            #     LV = int(linear_V + omega_V + omega_V)
            #     RV = int(linear_V - omega_V - omega_V)
            #     self.arduino_serial_drive_speed_cmd(LV, RV)
            linear_V = self.linear_base
            omega_V = self.omega_V

            if self.parkflag:
                linear_V = linear_V / 3.0
                # omega_V = omega_V / 3.0
                # self.speed_factor = max(
                #     self.slow_ratio,
                #     self.speed_factor - self.decay_rate
                # )
            # else:
            #     # 若解除 parkflag → 慢慢回到正常速度
            #     self.speed_factor = min(
            #         1.0,
            #         self.speed_factor + self.decay_rate
            #     )
            
            # linear_V *= self.speed_factor
            # omega_V *= self.speed_factor

            if self.dir < 0:
                linear_V = -linear_V

            LV = int(linear_V + omega_V + omega_V)
            RV = int(linear_V - omega_V - omega_V)

            self.arduino_serial_drive_speed_cmd(LV, RV)

        rospy.loginfo_throttle(0.2, f"LV={LV}, RV={RV}, align={self.is_aligning}, pause={self.interrupt_flag}, stop={self.stop_flag}")

    # ================= ROS 介面 =================
    def amr_control(self):
        rospy.init_node('amr_control')
        rospy.loginfo('Hello amr')

        # Publisher（先建立，讓串口 thread 可 publish）
        self.pub_car_data = rospy.Publisher('car_data', Int32MultiArray, queue_size=10)

        # Subscriber
        # rospy.Subscriber('arm_received',          Bool,    self.arm_callback,         tcp_nodelay=True)
        rospy.Subscriber('pid_enable',          Bool,    self.arm_callback,         tcp_nodelay=True)
        rospy.Subscriber('pid_topic',             Float64, self.get_and_start,        tcp_nodelay=True)
        rospy.Subscriber('stop_end',              Bool,    self.get_and_stop,         tcp_nodelay=True)
        rospy.Subscriber('interrupt_motion',      Bool,    self.interruptCallback,    tcp_nodelay=True)
        rospy.Subscriber('is_aligning',           Bool,    self.aligning_callback,    tcp_nodelay=True)
        rospy.Subscriber('init_dir',              Int8,    self.initDirCallback,      tcp_nodelay=True)
        rospy.Subscriber('start_park',              Int8,    self.parkCallback,      tcp_nodelay=True)
        # 50 Hz 控制迴圈
        rospy.Timer(rospy.Duration.from_sec(1.0/50.0), self.control_tick)

if __name__ == '__main__':
    AMR = control_command()
