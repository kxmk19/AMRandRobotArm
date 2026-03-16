#include "ros/ros.h"
#include "std_msgs/String.h"
#include "geometry_msgs/PoseStamped.h" //ndt_pose訊息格式
#include "nav_msgs/Odometry.h"         //aft_mapped_to_init訊息格式
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>

//監聽車子行進時的座標

double current_pose_x;  //定義變數，用於存取數據
double current_pose_y;
double current_pose_z;

double amcl_pose_x;  //定義變數，用於存取數據
double amcl_pose_y;
double amcl_pose_z;

double center_pose_x;
double center_pose_y;
double center_pose_z;

const double dx = -0.6; // 假設車輛中心在光達後方
const double dy = 0.0;
const double dz = 0.0;

ros::Publisher center_pose_pub;
ros::Publisher cached_waypoint_show_pub;
ros::Publisher marker_pub;//add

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

    double yaw = tf::getYaw(msg->pose.pose.orientation);

    //中心座標xyz
    center_pose_x = amcl_pose_x + (dx * cos(yaw));
    center_pose_y = amcl_pose_y + (dx * sin(yaw));
    center_pose_z = amcl_pose_z;

    geometry_msgs::PoseStamped center_msg;
    center_msg.header = msg->header;
    center_msg.pose.position.x = center_pose_x;
    center_msg.pose.position.y = center_pose_y;
    center_msg.pose.position.z = center_pose_z;

    //add
    center_msg.pose.orientation = msg->pose.pose.orientation;
    center_pose_pub.publish(center_msg);

    std::cout<<" Position AMCL "<<std::endl;
    std::cout<<" amcl_pose_x  = "<< amcl_pose_x<<std::endl;
    std::cout<<" amcl_pose_y  = "<< amcl_pose_y<<std::endl;
    std::cout<<" amcl_pose_z  = "<< amcl_pose_z<<std::endl;

    std::cout<<" Position center AMCL "<<std::endl;
    std::cout<<" center_pose_x  = "<< center_pose_x<<std::endl;
    std::cout<<" center_pose_y  = "<< center_pose_y<<std::endl;
    std::cout<<" center_pose_z  = "<< center_pose_z<<std::endl;
    std::cout<<std::endl;

    //可視化
    // visualization_msgs::MarkerArray global_path_plot_msg;
    // visualization_msgs::Marker global_path_plot_marker;
    // global_path_plot_marker.header.frame_id = "map";
    // global_path_plot_marker.ns = "car_marker";
    // global_path_plot_marker.type = visualization_msgs::Marker::LINE_STRIP;
    // global_path_plot_marker.action = visualization_msgs::Marker::ADD;
    // global_path_plot_marker.scale.x = 0.2;
    // global_path_plot_marker.scale.y = 0.2;
    // global_path_plot_marker.scale.z = 0.2;
    // global_path_plot_marker.color.a = 0.5;
    // global_path_plot_marker.color.r = 1.0;
    // global_path_plot_marker.color.g = 0.0;
    // global_path_plot_marker.color.b = 0.0;
    // global_path_plot_msg.markers.clear();
    // geometry_msgs::Point caxhed_point;
    // caxhed_point.x = center_pose_x;
    // caxhed_point.y = center_pose_y;
    // global_path_plot_marker.points.push_back(caxhed_point); 
    // global_path_plot_msg.markers.push_back(global_path_plot_marker);
    // cached_waypoint_show_pub.publish(global_path_plot_msg);

    //ROS_INFO("x_pose :%f  ",current_pose_x);
    //ROS_INFO("y_pose :%f  ",current_pose_y);
    //ROS_INFO("z_pose :%f  ",current_pose_z);

    //add
    // 創建並發布 Marker
    visualization_msgs::Marker marker;
    marker.header = msg->header; // 繼承消息頭
    marker.ns = "center_pose_marker";
    marker.id = 0;
    marker.type = visualization_msgs::Marker::ARROW; // 設置為軸符號
    marker.action = visualization_msgs::Marker::ADD;

    // 設置 Marker 的位置（與車輛中心對應）
    marker.pose.position.x = center_pose_x;
    marker.pose.position.y = center_pose_y;
    marker.pose.position.z = center_pose_z;

    // 設置 Marker 的朝向（與車輛的 Yaw 一致）
    marker.pose.orientation = msg->pose.pose.orientation;

    // 設置 Marker 的比例（控制軸的長度）
    marker.scale.x = 0.5; // X 軸長度
    marker.scale.y = 0.5; // Y 軸長度
    marker.scale.z = 0.5; // Z 軸長度

    // 設置 Marker 的顏色
    marker.color.r = 1.0; // 紅色
    marker.color.g = 1.0; // 綠色
    marker.color.b = 1.0; // 藍色
    marker.color.a = 1.0; // 不透明

    // 發布 Marker
    marker_pub.publish(marker);

    // 輸出到終端
    ROS_INFO("AMCL Position: x=%f, y=%f, z=%f", amcl_pose_x, amcl_pose_y, amcl_pose_z);
    ROS_INFO("Center Position: x=%f, y=%f, z=%f", center_pose_x, center_pose_y, center_pose_z);
   
}

int main(int argc, char** argv)  
{
    ros::init(argc, argv, "sub_car_center"); //初始化
    ROS_INFO("~~~~~sub_car_center code start~~~~");
    ros::NodeHandle nh;

    center_pose_pub = nh.advertise<geometry_msgs::PoseStamped>("/center_pose", 10);
    cached_waypoint_show_pub = nh.advertise<visualization_msgs::MarkerArray>("car_center",1000);

    //add
    marker_pub = nh.advertise<visualization_msgs::Marker>("/center_pose_marker", 10);

    ros::Subscriber amcl_pose_sub = nh.subscribe("/amcl_pose",100,current_pose_callback2);  // amcl定位資訊
    ros::Subscriber ndt_pose_sub = nh.subscribe("/odom",100,current_pose_callback);  
    //ros::Subscriber ndt_pose_sub = nh.subscribe("/ndt_pose",100,current_pose_callback);   //定義訂閱者，訂閱/ndt_pose，呼叫函式current_pose_callback
    //  /laser_odom_to_init   /aft_mapped_to_init   integrated_to_init
    ros::spin();
    return 0;
}