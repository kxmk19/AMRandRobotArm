#include "ros/ros.h"
#include "std_msgs/String.h"
#include "iostream"
#include "math.h" 
#include "geometry_msgs/PoseWithCovarianceStamped.h" // initialpose的訊息格式，起點座標
#include <geometry_msgs/PoseStamped.h>

// 發布起點＆終點座標
 
int main(int argc, char **argv)
{
  // 函式初始化，節點名稱goal_point
  ros::init(argc, argv, "goal_point");
  ROS_INFO("~~~~~goal_point code start~~~~");


  // 節點創建
  ros::NodeHandle nh; 

  // 定義發布者
  //原程式20241130 ～～
  // ros::Publisher pub_initial_point = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("initialpose", 10);  // 起點 topic = "initialpose"
  // ros::Publisher pub_goal_point = nh.advertise<geometry_msgs::PoseStamped>("move_base_simple/goal", 10);     // 終點 topic = "move_base_simple/goal"
  //新程式20241130 ～～ topic名稱更改
  ros::Publisher pub_initial_point = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("initial", 10); 
  ros::Publisher pub_goal_point = nh.advertise<geometry_msgs::PoseStamped>("goal", 10);    

  
  // 起點
  double initial_x = 0.0; 
  double initial_y = 0.0;   
  double initial_z = 0.0;

  // 終點
  // double goal_x = 5;
  // double goal_y = 9;   
  // double goal_z = 0.0;
  double goal_x = 4.4523468017578125;
  double goal_y = 1.051248550415039;   
  double goal_ori_z = 0.6386355464721075;
  double goal_ori_w = 0.7695093493793773;

  // 發布起點
  geometry_msgs::PoseWithCovarianceStamped pose_msg; // 定義一個geometry_msgs::PoseWithCovarianceStamped此格式的消息，放在pose_msg裡
  // pose_msg.header.stamp = ros::Time::now();          // stamp時間戳
  pose_msg.header.frame_id = "map";                  // frame_id座標系名稱
  pose_msg.pose.pose.position.x = initial_x;         // 加入x座標
  pose_msg.pose.pose.position.y = initial_y;         // 加入y座標
  // pose_msg.pose.pose.position.z = initial_z;         // 加入z座標
  // pose_msg.pose.pose.orientation.x = 0.0;            // orientation四位數
  // pose_msg.pose.pose.orientation.y = 0.0;  
  // pose_msg.pose.pose.orientation.z = 0.0;            
  // pose_msg.pose.pose.orientation.w = 1.0; 
  for(int i = 0; i < 2; i++) //發布1次
  {    
    pub_initial_point.publish(pose_msg);           // 發布者，發布消息pose_msg，對象initialpose
    sleep(1);                                      // 等待1秒
    ROS_INFO("Setting to initial point :(%f,%f)",initial_x,initial_y); // 終端界面顯示，給定的x，y座標。顯示發布出去的訊息。
  }

  // 發布終點
  geometry_msgs::PoseStamped pose_msg2; // 定義一個geometry_msgs::PoseStamped此格式的消息，放在pose_msg2裡
  // pose_msg2.header.stamp = ros::Time::now();       // stamp時間戳
  pose_msg2.header.frame_id = "map";               // frame_id座標系名稱
  pose_msg2.pose.position.x = goal_x;              // 加入x座標
  pose_msg2.pose.position.y = goal_y;              // 加入y座標
  // pose_msg2.pose.position.z = goal_z;              // 加入z座標
  // pose_msg2.pose.orientation.x = 0.0;              // orientation四位數
  // pose_msg2.pose.orientation.y = 0.0;  
  pose_msg2.pose.orientation.z = goal_ori_z;            
  pose_msg2.pose.orientation.w = goal_ori_w; 
  for(int i = 0; i < 1; i++) //發布1次
  {    
    pub_goal_point.publish(pose_msg2);           // 發布者，發布消息pose_msg，對象move_base_simple/goal
    sleep(1);                                       // 等待1秒
    ROS_INFO("Setting to goal point :(%f,%f)",goal_x,goal_y); // 終端界面顯示，給定的x，y座標。顯示發布出去的訊息。
  }

  return 0;
}

// rviz topic list
/*
/clicked_point
/initialpose
/move_base_simple/goal
*/

// 訊息格式
// geometry_msgs::PoseWithCovarianceStamped