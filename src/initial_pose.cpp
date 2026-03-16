#include "ros/ros.h"
#include "std_msgs/String.h"
#include "iostream"
#include "geometry_msgs/PoseWithCovarianceStamped.h" //initialpose的訊息格式，起點座標
#include "math.h"  //引入數學函式庫
//發布初始座標
 
int main(int argc, char **argv)
{
  ros::init(argc, argv, "initial_pose");//函式初始化，節點名稱pose_estimate_2d
  ros::NodeHandle nh; //節點創建
  ros::Publisher initial_pose_pub = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("initialpose", 10); //定義發布者，對象topic是initialpose

  double x_pose = 0.013608599820122108;  //2024-10-29-21-07-39.bag  //mapnew_copy.yaml
  double y_pose = -0.007739719768096942;   
  double z_pose = 0.0;
  double ori_z = -0.027501374379220775;
  double ori_w = 0.999621765673024;

  // double x_pose = 0.0; 
  // double y_pose = 0.0;   
  // double z_pose = 0.0;

  geometry_msgs::PoseWithCovarianceStamped pose_msg; //定義一個geometry_msgs::PoseWithCovarianceStamped此格式的消息，放在pose_msg裡
 
  pose_msg.header.stamp = ros::Time::now(); //stamp時間戳
  pose_msg.header.frame_id = "map";         //frame_id座標系名稱
  pose_msg.pose.pose.position.x = x_pose;   //加入x座標
  pose_msg.pose.pose.position.y = y_pose;   //加入y座標
  pose_msg.pose.pose.position.z = z_pose;   //加入y座標

  pose_msg.pose.pose.orientation.x = 0.0;  //orientation四位數
  pose_msg.pose.pose.orientation.y = 0.0; 
  pose_msg.pose.pose.orientation.z = ori_z;  
  pose_msg.pose.pose.orientation.w = ori_w; 
    
  for(int i = 0; i < 5; i++) //發布5次
  {    
      initial_pose_pub.publish(pose_msg); //發布者，發布消息pose_msg，對象initialpose
      ROS_INFO("Setting to :(%f,%f)",x_pose,y_pose); 
      sleep(1);          //等待1秒
  }

  //ROS_INFO("Setting to :(%f,%f)",x_pose,y_pose); //終端界面顯示，給定的x，y座標。顯示發布出去的訊息。

  return 0;
}

