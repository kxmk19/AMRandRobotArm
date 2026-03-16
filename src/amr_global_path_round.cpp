#include <ros/ros.h>
#include <iostream>
#include <sstream>  //字串切割
#include <std_msgs/String.h>
#include <fstream>  //檔案的輸入輸出
#include <math.h>
#include <tf/tf.h>
#include <std_msgs/Float64MultiArray.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseStamped.h>

#include <std_msgs/Bool.h>

#include <std_msgs/Int8.h>


double k;
std::vector<std::string> pose_vector;
std::vector<double> pose_array;
std::vector<double> pose_to_localpath;

// 存儲三條路徑的 CSV 檔案路徑
std::vector<std::string> csv_files = {
    // "/home/alpaca/nav/src/csv_data/pt1.csv",
    // "/home/alpaca/nav/src/csv_data/tg1.csv",
    // "/home/alpaca/nav/src/csv_data/gb1.csv"
    //"/home/alpaca/0617exp/test0617w-2.5.csv"
    // "/home/alpaca/0617exp/test0617w-10s.csv",
    // "/home/alpaca/0617exp/test0617w-10s.csv"
    // "/home/alpaca/0617exp/test1119-10s.csv",
    // "/home/alpaca/0617exp/test1119-10s.csv"
    "/home/alpaca/0617exp/test1202.csv",
    "/home/alpaca/0617exp/test1202_2.csv"
};
size_t current_path_index = 0; // 當前使用的路徑索引
bool stop_end_received = false;

void stopEndCallback(const std_msgs::Bool::ConstPtr& msg)
{
    stop_end_received = msg->data;
}

void readCSV(const std::string& file_path, std::vector<double>& pose_to_localpath)
{
    std::ifstream inFile(file_path, std::ios::in);
    if (inFile.fail())
    {
        ROS_ERROR("Failed to read waypoint.csv ");
        return;
    }

    pose_vector.clear();
    pose_array.clear();
    pose_to_localpath.clear();

    std::string line;
    while (getline(inFile, line))
    {
        std::istringstream cut(line);
        std::string num;
        while (getline(cut, num, ','))
        {
            pose_vector.push_back(num);
        }
    }

    for (int m = 0; m < pose_vector.size() - 2; m++)
    {
        k = std::stod(pose_vector[m + 2]);
        pose_array.push_back(k);
    }

    for (size_t i = 0; i < pose_array.size(); i += 2)
    {
        pose_to_localpath.push_back(pose_array[i]);
        pose_to_localpath.push_back(pose_array[i + 1]);
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "amr_global_path_round");
    ROS_INFO("~~~~~global path start~~~~");
    ros::NodeHandle nh;

    // Publisher
    ros::Publisher pub = nh.advertise<std_msgs::Float64MultiArray>("array_topic", 100, true);
    ros::Publisher cached_waypoint_show_pub_ = nh.advertise<visualization_msgs::MarkerArray>("global_path", 1000);

    // Subscriber
    ros::Subscriber stop_end_sub = nh.subscribe("true_stop", 1, stopEndCallback);

    // ros::Publisher init_dir_pub   = nh.advertise<std_msgs::Int8>("/init_dir", 1);

    // ros::Publisher init_dir_pub   = nh.advertise<std_msgs::Int8>("/init_dir", 1, true);

    // 初始讀取第一條路徑
    readCSV(csv_files[current_path_index], pose_to_localpath);

    std_msgs::Float64MultiArray pose_msg;
    pose_msg.data = pose_to_localpath;

    visualization_msgs::MarkerArray global_path_plot_msg;
    visualization_msgs::Marker global_path_plot_marker;
    global_path_plot_marker.header.frame_id = "map";
    global_path_plot_marker.ns = "cached_waypoint_marker";
    global_path_plot_marker.type = visualization_msgs::Marker::LINE_STRIP;
    global_path_plot_marker.action = visualization_msgs::Marker::ADD;
    global_path_plot_marker.scale.x = 0.2;
    global_path_plot_marker.scale.y = 0.2;
    global_path_plot_marker.scale.z = 0.2;
    global_path_plot_marker.color.a = 0.5;
    global_path_plot_marker.color.r = 0.2;
    global_path_plot_marker.color.g = 0.5;
    global_path_plot_marker.color.b = 0.1;

    global_path_plot_msg.markers.clear();
    geometry_msgs::Point cached_point;

    for (size_t i = 0; i < pose_to_localpath.size(); i += 2)
    {
        cached_point.x = pose_to_localpath[i];
        cached_point.y = pose_to_localpath[i + 1];
        global_path_plot_marker.points.push_back(cached_point);
    }
    global_path_plot_msg.markers.push_back(global_path_plot_marker);

    while (ros::ok())
    {
        if (stop_end_received)
        {
            // 切換到下一條路徑
            current_path_index = (current_path_index + 1) % csv_files.size(); // 循環切換
            ROS_INFO("Switching to next path: %s", csv_files[current_path_index].c_str());

            // 讀取新的 CSV 檔案
            readCSV(csv_files[current_path_index], pose_to_localpath);

            // 更新 pose_msg
            pose_msg.data = pose_to_localpath;

            // 更新可視化路徑
            global_path_plot_msg.markers.clear();
            global_path_plot_marker.points.clear();
            for (size_t i = 0; i < pose_to_localpath.size(); i += 2)
            {
                cached_point.x = pose_to_localpath[i];
                cached_point.y = pose_to_localpath[i + 1];
                global_path_plot_marker.points.push_back(cached_point);
            }
            global_path_plot_msg.markers.push_back(global_path_plot_marker);

            // int dir = (current_path_index % 2 == 0) ? +1 : -1;
            // int dir = (current_path_index % 2 == 0) ? +1 : +1;
            // std_msgs::Int8 dir_msg;  dir_msg.data = static_cast<int8_t>(dir);

            // init_dir_pub.publish(dir_msg);
            // ROS_INFO("init_dir=%d", dir);

            stop_end_received = false;
        }

        pub.publish(pose_msg);
        cached_waypoint_show_pub_.publish(global_path_plot_msg);
        ros::spinOnce();
        sleep(1);
    }

    ROS_INFO("publish_end!");
    return 0;
}
