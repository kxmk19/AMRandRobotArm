#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import PoseStamped
import httpx
import json
from openai import OpenAI
from std_msgs.msg import Bool

# 初始化OpenAI客户端
api_key = ""
client = OpenAI(api_key = api_key)

# emergency_prompt = ""

def amcl_pose_callback(msg):
     global current_pose
     current_pose = msg
     rospy.loginfo("Received pose from amcl.")
     amcl_pose_sub.unregister()

import re
import json

def extract_json(text: str):
    text = text.strip()

    # 去掉 ```json ... ``` 或 ``` ... ```
    text = re.sub(r"^```json\s*", "", text, flags=re.IGNORECASE)
    text = re.sub(r"^```\s*", "", text)
    text = re.sub(r"\s*```$", "", text)

    # 保險：只抓第一個 { 到最後一個 }
    start = text.find("{")
    end = text.rfind("}")
    if start == -1 or end == -1:
        raise ValueError("No JSON object found")

    text = text[start:end+1]
    return text

def user_message_callback(data):
    rospy.loginfo("Received from user: %s", data.data)

    user_input = data.data.lower()
    if "move" not in user_input:
        rospy.loginfo("Ignoring user input, as it does not contain 'move'.")
        return
    
    global amcl_pose_sub
    # amcl_pose_sub = rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, amcl_pose_callback)
    amcl_pose_sub = rospy.Subscriber("/mpc_new_pose", PoseWithCovarianceStamped, amcl_pose_callback)
    # amcl_pose_sub = rospy.Subscriber("/initialpose", PoseWithCovarianceStamped, amcl_pose_callback)


    rospy.sleep(1)

    if current_pose is not None:
        initial_x = current_pose.pose.pose.position.x
        initial_y = current_pose.pose.pose.position.y
        # initial_orientation = current_pose.pose.pose.orientation
    else:
         rospy.loinfo("no position in!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!")

    prompt = f'''Consider the following ontology:

    astar goal:
    pickup area = {{x: 2.9906811714172363, y:-0.9785704612731934, z: 0.0}} 
 
    detection area = {{x: 6.9168548583984375, y:6.818928241729736, z: 0.0}} 
    detection area = {{x: 8.497503280639648, y:11.165712356567383, z: 0.0}} 
    qualified product area = {{x: 11.000207901000977, y:15.841816902160645, z: 0.0}} 
    qualified product area = {{x: 10.44399642944336, y:19.36966323852539, z: 0.0}} 
    defective product area = {{x: 7.467158317565918, y:22.02618980407715, z: 0.0}} 
    defective product area = {{x: 7.714614391326904, y:20.18401527404785, z: 0.0}} 

    dock goal:
    pickup area = {{x: 0.06474424302577972, y:-0.0752076894044876, z: 0.0, "orientation": {{"x": 0.0, "y": 0.0, "z": 0.005500000000, "w": 0.980000000000}}}}
    detection area = {{x: 5.642799377441406, y:8.966869354248047, z: 0.0, "orientation": {{"x": 0.0, "y": 0.0, "z": 0.7092206604937842, "w": 0.7049865635093767}}}}
    qualified product area = {{x: 11.971866607666016, y:18.02365608215332, z: 0.0, "orientation": {{"x": 0.0, "y": 0.0, "z": 0.7036149629407492, "w": 0.7105814407412342}}}}
    defective product area = {{x: 5.838748931884766, y:20.98843002319336, z: 0.0, "orientation": {{"x": 0.0, "y": 0.0, "z": -0.7039430886703918, "w": 0.7102563818179946}}}}

    
    You will be given human language prompts, and you need to follow below.

    Selection rule for astar goal:
    - For areas that have two astar goals:
        • Compare the current robot initial.y with the dock goal y of that area.
        • If initial.y > dock_goal.y → choose the astar goal with the larger y.
        • If initial.y <= dock_goal.y → choose the astar goal with the smaller y.
    - If the area has only one astar goal (pickup area), use that one directly.

    determine the starting point ("initial") and the ending point ("goal") based on input.


    Current robot position (from AMCL):
    initial = {{x: __INITIAL_X__, y: __INITIAL_Y__}}
    Use this Current robot position for initial.

Return only:
{{
  "initial": {{"x": __INITIAL_X__, "y": __INITIAL_Y__, "z": 0.0}},
  "astargoal": {{"x": 0.0, "y": 0.0, "z": 0.0}},
  "dockgoal": {{"x": 0.0, "y":0.0, "z":0.0, "orientation":{{"x":0.0, "y":0.0, "z":0.0, "w":1}}}}
}}
    '''
    prompt = prompt.replace("__INITIAL_X__", str(initial_x)).replace("__INITIAL_Y__", str(initial_y))
    


    # Current robot position (from AMCL):
    # initial = {{x: {initial_x}, y: {initial_y}}}
    # Use this Current robot position for initial.

    # Return only:

    # {
    # "initial": {"x": {initial_x}, "y": {initial_y}, "z": 0.0},
    # "goal": {"x": 0.0, "y": 0.0, "z": 0.0}
    # }

#     You will be given human language prompts, and you need to return a JSON conformant to the ontology. Don't generate any irrelevant words including "json".
    
#     determine the starting point ("initial") and the ending point ("goal") base on input.
# **Current robot position (from AMCL):**
#     initial = {{x: {initial_x}, y: {initial_y}}} use this Current robot position for initial.
# Here is an example of the required format. Ensure your response follows this structure, but calculate the values dynamically based on the user_input, Don't generate any irrelevant words:

# you will receive an user input like "move to B area." or "move to C" ...etc.
# returns: {{
#   "initial": {{"x": {initial_x}, "y": {initial_y}, "z": 0.0}},
#   "goal": {{"x": 4.000000000000000, "y": 9.000000000000000, "z": 0}}
# }}
#\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\\
# user_input: "move from A area to B area."    
# 這裡的prompt要新加一個讀到的當下位置？
# based on the relative position of initial point and goal point to decide the orientation and make sure the norm of the orientation quaternion must be 1.Try to make the initial pose's arrow point toward the final position base on the orientation of it.
# Then calculate the orientation for both points in terms of quaternions. The orientation should reflect the direction from "initial" to "goal" such that the arrow points from "initial" to "goal", consider the best arrow direction for the hybrid A* algorithm to calculate. 
# you will receive an user input like "move from A area to B area." or "move to C, and now you are at D" ...etc, you need to consider the starting and end position be careful deciding of the orientation between them.
# returns: {
#   "initial": {"x": 0.000000000000000, "y": 0.000000000000000, "z": 0.0, "orientation": {"x": 0.0, "y": 0.0, "z": 0.180000000000, "w": 0.980000000000}},
#   "goal": {"x": 4.000000000000000, "y": 9.000000000000000, "z": 0, "orientation": {"x": 0.0, "y": 0.0, "z": 0.890000000000, "w": 0.450000000000}}
# }
    # emergency_callback(c_stage)

    fprompt = prompt + data.data

    # 向GPT发送请求，并获取回复
    completion = client.chat.completions.create(
        model="gpt-4o",
        messages=[
            {"role": "system", "content": ("You are a helpful assistant. you need to analyze natural language input and tell what to do."
            ),},
            {"role": "user", "content": fprompt}  # 使用接收到的用户消息
        ]
    )

    # 获取GPT的回复
    gpt_reply = completion.choices[0].message.content
    rospy.loginfo("GPT Reply: %s", gpt_reply)

    data = extract_json(gpt_reply)
    
    parsed_response = json.loads(data)

    rospy.loginfo("json part: %s", data)
    
    if "initial" in parsed_response:
            initial_pose_data = parsed_response["initial"]
            initial_pose = PoseWithCovarianceStamped()
            initial_pose.header.frame_id = "map"
            initial_pose.header.stamp = rospy.Time.now()
            initial_pose.pose.pose.position.x = initial_pose_data["x"]
            initial_pose.pose.pose.position.y = initial_pose_data["y"]
        #     initial_pose.pose.pose.position.z = initial_pose_data["z"]
            # initial_pose.pose.pose.orientation.x = initial_pose_data["orientation"]["x"]
            # initial_pose.pose.pose.orientation.y = initial_pose_data["orientation"]["y"]
            # initial_pose.pose.pose.orientation.z = initial_pose_data["orientation"]["z"]
            # initial_pose.pose.pose.orientation.w = initial_pose_data["orientation"]["w"]
            
        #     initial_pose.pose.covariance = [
    	# 	0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
    	# 	0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
    	# 	0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    	# 	0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    	# 	0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
    	# 	0.0, 0.0, 0.0, 0.0, 0.0, 0.06853892326654787
		# ]
            initialpose_publisher.publish(initial_pose)
            # rospy.loginfo("Published to /initialpose")
            rospy.loginfo("Published to /initial")
    
    if "astargoal" in parsed_response:
            goal_data = parsed_response["astargoal"]
            goal_pose = PoseStamped()
            goal_pose.header.frame_id = "map"
            goal_pose.header.stamp = rospy.Time.now()
            goal_pose.pose.position.x = goal_data["x"]
            goal_pose.pose.position.y = goal_data["y"]
            # goal_pose.pose.position.z = goal_data["z"]
            # goal_pose.pose.orientation.x = goal_data["orientation"]["x"]
            # goal_pose.pose.orientation.y = goal_data["orientation"]["y"]
            # goal_pose.pose.orientation.z = goal_data["orientation"]["z"]
            # goal_pose.pose.orientation.w = goal_data["orientation"]["w"]
            goal_publisher.publish(goal_pose)
            # rospy.loginfo("Published to /move_base_simple/goal")
            rospy.loginfo("Published to /goal")
    
    if "dockgoal" in parsed_response:
            dgoal_data = parsed_response["dockgoal"]
            dgoal_pose = PoseStamped()
            dgoal_pose.header.frame_id = "map"
            dgoal_pose.header.stamp = rospy.Time.now()
            dgoal_pose.pose.position.x = dgoal_data["x"]
            dgoal_pose.pose.position.y = dgoal_data["y"]
            # goal_pose.pose.position.z = goal_data["z"]
            dgoal_pose.pose.orientation.x = dgoal_data["orientation"]["x"]
            dgoal_pose.pose.orientation.y = dgoal_data["orientation"]["y"]
            dgoal_pose.pose.orientation.z = dgoal_data["orientation"]["z"]
            dgoal_pose.pose.orientation.w = dgoal_data["orientation"]["w"]
            dgoal_publisher.publish(dgoal_pose)
            # rospy.loginfo("Published to /move_base_simple/goal")
            rospy.loginfo("Published to /dgoal")

    # publish
    gpt_reply_pub.publish(gpt_reply)
    rospy.sleep(5)
    pause_pub.publish(Bool(data=False))
    
# def path_status_callback1(msg):
#     if msg.data == "finish!!!":
#     	reply = String()
#     	reply.data = "success!!!!!!"
#     	path_planned_pub.publish(reply)
#     	rospy.loginfo("yaaaaaa")
#     else:
#     	replyd = String()
#     	replyd.data = "failed"
#     	path_planned_pub.publish(replyd)
#     	rospy.loginfo("noooooo")

# def emergency_callback(c_stage):
#     global emergency_prompt
#     rospy.loginfo("new task in!!!: %s", c_stage.data)
#     # 存成msg形式放進prompt裡
#     emergency_prompt = f"emergency_task: {c_stage.data}"

if __name__ == '__main__':
    try:
        rospy.init_node('chatgpt_ros_node', anonymous=True)
        #publisher
        # initialpose_publisher = rospy.Publisher("initialpose", PoseWithCovarianceStamped, queue_size=10)
        # goal_publisher = rospy.Publisher("move_base_simple/goal", PoseStamped, queue_size=10)
        initialpose_publisher = rospy.Publisher("/initial", PoseWithCovarianceStamped, queue_size=10)
        goal_publisher = rospy.Publisher("/goal", PoseStamped, queue_size=10)
        dgoal_publisher = rospy.Publisher("/dockgoal", PoseStamped, queue_size=10)
        # subscibe
        # rospy.Subscriber("user_to_gpt", String, user_message_callback)
        rospy.Subscriber("/taskcome", String, user_message_callback)
        # rospy.Subscriber("/path_status", String, path_status_callback1)
        # rospy.Subscriber("/current_stage", String, emergency_callback)
        pause_pub = rospy.Publisher("/pause_motion", Bool, queue_size=10)

        # publisher for gpt reply
        gpt_reply_pub = rospy.Publisher("gpt_reply_to_user", String, queue_size=10)
        # path_planned_pub = rospy.Publisher("/path_check", String, queue_size=10)

        rospy.spin()
    except rospy.ROSInterruptException:
        pass
