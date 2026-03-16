#!/usr/bin/env python3
# import rospy
# from std_msgs.msg import Bool, String
# import json

# class TaskDispatcher:
#     def __init__(self):
#         self.task_list = []
#         self.current_index = 0
#         self.task_ready = False
#         self.waiting_for_stop = False

#         rospy.Subscriber("/task_list", String, self.task_list_callback)
#         rospy.Subscriber("/stop_end", Bool, self.stop_end_callback)

#         self.task_pub = rospy.Publisher("/taskcome", String, queue_size=10)
#         self.pause_pub = rospy.Publisher("/pause_motion", Bool, queue_size=10)

#     def task_list_callback(self, msg):
#         self.task_list = json.loads(msg.data)
#         self.current_index = 0
#         self.task_ready = True
#         rospy.loginfo("📋 任務清單已載入，共 %d 項", len(self.task_list))

#         rospy.sleep(1)
#         self.send_next_task()

#     def stop_end_callback(self, msg):
#         if msg.data and self.task_ready:
#             rospy.loginfo("✅ 任務 %d 已完成", self.current_index)
#             self.current_index += 1
#             self.waiting_for_stop = False
#             if self.current_index < len(self.task_list):
#                 rospy.sleep(1)
#                 self.send_next_task()
#             else:
#                 rospy.loginfo("🎉 所有任務已完成")
#                 self.pause_pub.publish(Bool(data=True))
#                 self.task_ready = False

#     def send_next_task(self):
#         next_task = self.task_list[self.current_index]
#         rospy.loginfo("🚀 發送任務 %d：%s", self.current_index + 1, next_task)
#         self.pause_pub.publish(Bool(data=False))
#         rospy.sleep(1)
#         self.task_pub.publish(String(data=next_task))
        
#         self.waiting_for_stop = True

# if __name__ == '__main__':
#     rospy.init_node("task_dispatcher")
#     TaskDispatcher()
#     rospy.spin()

import rospy, json
from std_msgs.msg import Bool, String

class TaskDispatcher:
    def __init__(self):
        self.tasks = []
        self.i = -1
        self.active = False

        rospy.Subscriber("/task_list", String, self.on_list, queue_size=1)
        rospy.Subscriber("/stop_end", Bool, self.on_stop, queue_size=10)

        self.pub_task = rospy.Publisher("/taskcome", String, queue_size=10)
        self.pub_pause = rospy.Publisher("/pause_motion", Bool, queue_size=10)
        self.pub_status = rospy.Publisher("/task_status", String, queue_size=10)  # {"index":i,"total":N,"active":true/false}

        # 用 timer 定期心跳回報狀態（非必要，但對監控/除錯好用）
        rospy.Timer(rospy.Duration(0.5), self._heartbeat)

    def on_list(self, msg):
        try:
            data = json.loads(msg.data)
            assert isinstance(data, list)
            self.tasks = data
            self.i = -1
            self.active = False
            rospy.loginfo("📋 接收任務清單: %d", len(self.tasks))
            self._next()
        except Exception as e:
            rospy.logwarn("task_list parse error: %s", e)

    def on_stop(self, msg):
        if not self.active: return
        if not msg.data: return
        rospy.loginfo("✅ 任務 %d 完成: %s", self.i+1, self.tasks[self.i])
        self.active = False
        self._next()

    def _next(self):
        if not self.tasks:
            self._publish_pause(True)
            self._emit_status()
            return
        if self.i+1 >= len(self.tasks):
            rospy.loginfo("🎉 全部完成")
            self._publish_pause(True)
            self._emit_status()
            return
        # 下一個
        self.i += 1
        task = self.tasks[self.i]
        rospy.loginfo("🚀 派發任務 %d/%d: %s", self.i+1, len(self.tasks), task)
        self._publish_pause(False)
        self.pub_task.publish(String(data=task))
        self.active = True
        self._emit_status()

    def _publish_pause(self, flag):
        self.pub_pause.publish(Bool(data=flag))

    def _emit_status(self):
        status = json.dumps({"index": self.i, "total": len(self.tasks), "active": self.active})
        self.pub_status.publish(String(data=status))

    def _heartbeat(self, *_):
        # 定期回報狀態，可讓 UI 或監控面板取用
        self._emit_status()

if __name__ == "__main__":
    rospy.init_node("task_dispatcher")
    TaskDispatcher()
    rospy.spin()

