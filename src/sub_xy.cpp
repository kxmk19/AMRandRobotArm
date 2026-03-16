#include "ros/ros.h"
#include "std_msgs/String.h"
#include "geometry_msgs/PoseStamped.h" //ndt_pose訊息格式
#include "nav_msgs/Odometry.h"         //aft_mapped_to_init訊息格式
#include "geometry_msgs/PoseWithCovarianceStamped.h"


//監聽車子行進時的座標

double current_pose_x;  //定義變數，用於存取數據
double current_pose_y;
double current_pose_z;

double amcl_pose_x;  //定義變數，用於存取數據
double amcl_pose_y;
double amcl_pose_z;


//ConstPrt = const pointer 指針，透過引用的方式傳遞數據，須加上＆。
//定義函數，進行訂閱監聽，並將訊息顯示於終端
void current_pose_callback(const nav_msgs::OdometryConstPtr &msg )  //使用msg定義訊息格式為geometry_msgs::PoseStamped  //nav_msgs::OdometryConstPtr  //geometry_msgs::PoseStampedConstPtr
{
    //使用aft_mapped_to_init
    //geometry_msgs::Pose pose = msg->pose.pose;
    current_pose_x = msg -> pose.pose.position.x; //引用z座標，存於current_pose_x  //z
    current_pose_y = msg -> pose.pose.position.y;//x
    current_pose_z = msg -> pose.pose.position.z;//y

    //使用ndt_pose
    //current_pose_x = msg -> pose.position.x; //引用x座標，存於current_pose_x
    //current_pose_y = msg -> pose.position.y;
    //current_pose_z = msg -> pose.position.z;

    std::cout<<" Position "<<std::endl;
    std::cout<<" current_pose_x  = "<< current_pose_x<<std::endl;
    std::cout<<" current_pose_y  = "<< current_pose_y<<std::endl;
    std::cout<<" current_pose_z  = "<< current_pose_z<<std::endl;
    std::cout<<std::endl;
    //ROS_INFO("x_pose :%f  ",current_pose_x);
    //ROS_INFO("y_pose :%f  ",current_pose_y);
    //ROS_INFO("z_pose :%f  ",current_pose_z);
   
}

//amcl
void current_pose_callback2(const geometry_msgs::PoseWithCovarianceStampedConstPtr &msg)  
{

    amcl_pose_x = msg -> pose.pose.position.x; 
    amcl_pose_y = msg -> pose.pose.position.y;
    amcl_pose_z = msg -> pose.pose.position.z;

    std::cout<<" Position AMCL "<<std::endl;
    std::cout<<" amcl_pose_x  = "<< amcl_pose_x<<std::endl;
    std::cout<<" amcl_pose_y  = "<< amcl_pose_y<<std::endl;
    std::cout<<" amcl_pose_z  = "<< amcl_pose_z<<std::endl;
    std::cout<<std::endl;
    //ROS_INFO("x_pose :%f  ",current_pose_x);
    //ROS_INFO("y_pose :%f  ",current_pose_y);
    //ROS_INFO("z_pose :%f  ",current_pose_z);
   
}

int main(int argc, char** argv)  
{
    ros::init(argc, argv, "sub_xy"); //初始化
    ROS_INFO("~~~~~sub_xy code start~~~~");
    ros::NodeHandle nh;
    ros::Subscriber amcl_pose_sub = nh.subscribe("/amcl_pose",100,current_pose_callback2);  // amcl定位資訊
    ros::Subscriber ndt_pose_sub = nh.subscribe("/odom",100,current_pose_callback);  
    //ros::Subscriber ndt_pose_sub = nh.subscribe("/ndt_pose",100,current_pose_callback);   //定義訂閱者，訂閱/ndt_pose，呼叫函式current_pose_callback
    //  /laser_odom_to_init   /aft_mapped_to_init   integrated_to_init
    ros::spin();
    return 0;
}