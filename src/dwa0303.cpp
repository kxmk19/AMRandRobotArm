#include <ros/ros.h>
#include <math.h>
#include <tf/tf.h>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <std_msgs/Bool.h>
#include <std_msgs/Int32.h>
#include <std_msgs/UInt64.h>
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Pose2D.h"
#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Float64MultiArray.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <vector>
#include <cmath>
#include "nav_msgs/Odometry.h"
#include "visualization_msgs/MarkerArray.h"
#include "nav_msgs/Path.h"

class DWA_Navigation
{
private:
    ros::NodeHandle nh;
    ros::Publisher waypoint_pub;
    ros::Publisher pub_stop_end;
    ros::Subscriber laser_sub;
    ros::Subscriber path_sub;
    ros::Subscriber amcl_sub;
    
    double max_lin_vel = 2.0;  // 最大線速度 (m/s)
    double max_ang_vel = 1.5;  // 最大角速度 (rad/s)
    double dt = 0.1;           // 取樣時間 (秒)
    double predict_time = 1.0; // 預測時間範圍 (秒)
    int num_samples = 10;      // 速度取樣數
    double safe_distance = 0.1; // 避障安全距離

    std::vector<float> laser_ranges;
    std_msgs::Bool stop_msg;
    std::vector<std::pair<double, double>> global_path; // A* 路徑 (x, y) 座標點
    double robot_x = 0.0, robot_y = 0.0;

public:
    DWA_Navigation()
    {
        waypoint_pub = nh.advertise<std_msgs::Float64MultiArray>("/mpc_waypoints", 1000);
        pub_stop_end = nh.advertise<std_msgs::Bool>("/stop_end",1);
        laser_sub = nh.subscribe("/scan", 10, &DWA_Navigation::laserCallback, this);
        path_sub = nh.subscribe("/array_topic", 10, &DWA_Navigation::pathCallback, this);
        amcl_sub = nh.subscribe("/amcl_pose", 10, &DWA_Navigation::amclCallback, this);
    }

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr &msg)
    {
        laser_ranges = msg->ranges;
    }

    void pathCallback(const std_msgs::Float64MultiArray::ConstPtr &msg)
    {
        global_path.clear();
        for (size_t i = 0; i < msg->data.size(); i += 2)
        {
            double x = msg->data[i];
            double y = msg->data[i + 1];
            global_path.emplace_back(x, y);
            //std::cout<<"x = "<< x <<" y = "<< y <<std::endl;
        }
    }

    void amclCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg)
    {
        robot_x = msg->pose.pose.position.x;
        robot_y = msg->pose.pose.position.y;
    }

    double evaluateTrajectory(double v, double w, double &best_x, double &best_y)
    {
        double score = 0.0;
        double x = robot_x, y = robot_y, theta = 0.0;

        for (double t = 0; t < predict_time; t += dt)
        {
            x += v * dt * cos(theta);
            y += v * dt * sin(theta);
            theta += w * dt;

            if (!isSafe(x, y))
                return -1.0;
        }

        best_x = x;
        best_y = y;

        score += 1.0 * v; // 速度越快越好
        score -= 0.5 * fabs(w); // 避免過大角速度
        score += 1.0 * followPath(x, y); // 貼近 A*
        score += 0.5 * smoothControl(v, w); // 平滑控制

        return score;
    }

    bool isSafe(double x, double y)
    {
        for (size_t i = 0; i < laser_ranges.size(); i++)
        {
            if (laser_ranges[i] < safe_distance)
                ROS_WARN("crash!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
                return false;
        }
        return true;
    }

    void dwaPlanner()
    {
        double best_x = 0.0, best_y = 0.0;
        double best_score = -1.0;
        bool has_valid_trajectory = false;

        for (int i = 0; i < num_samples; i++)
        {
            for (int j = 0; j < num_samples; j++)
            {
                double v = (i / (double)num_samples) * max_lin_vel;
                double w = ((j / (double)num_samples) * 2 - 1) * max_ang_vel;
                
                double x, y;
                double score = evaluateTrajectory(v, w, x, y);
                if (score > best_score)
                {
                    best_score = score;
                    best_x = x;
                    best_y = y;
                    std::cout<<"x = "<< best_x <<" y = "<< best_y <<std::endl;
                }
            }
            has_valid_trajectory = true;
        }

        std_msgs::Bool stop_msg;
        if (!has_valid_trajectory||isGoalReached()) 
        {
        stop_msg.data = true; // 沒有可行軌跡 或 抵達目標 -> 停止
        pub_stop_end.publish(stop_msg);
        ROS_WARN("STOP!!!!!!!!!!!!!!!!");
        }
        else 
        {
        stop_msg.data = false; // 繼續移動
        ROS_INFO("running.....................");
        }
        

        //if (has_valid_trajectory)
        std_msgs::Float64MultiArray waypoint_msg;
        waypoint_msg.data.push_back(best_x);
        waypoint_msg.data.push_back(best_y);
        waypoint_pub.publish(waypoint_msg);
    }

    bool isGoalReached()
    {
    if (global_path.size() < 3) return false; // 確保有足夠的路徑點

    size_t target_index = global_path.size() - 3; // 倒數第 3 個點
    double goal_x = global_path[target_index].first;
    double goal_y = global_path[target_index].second;
    double distance = std::hypot(robot_x - goal_x, robot_y - goal_y);

    return distance < 0.3; // 如果機器人距離倒數第 3 個點小於 0.3m，則視為接近目標
    }

    double followPath(double x, double y) {
        if (global_path.empty()) return 0.0;
        
        double min_dist = std::numeric_limits<double>::max();
        for (const auto& point : global_path) {
            double dist = std::hypot(x - point.first, y - point.second);
            if (dist < min_dist) {
                min_dist = dist;
            }
        }
        
        return std::exp(-min_dist); // 距離越小，分數越高
    }

    double smoothControl(double v, double w) {
        return 1.0 / (1.0 + fabs(w)); // 角速度越小越平滑
    }
};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "dwa_navigation");
    DWA_Navigation dwa;
    ros::Rate rate(10);

    while (ros::ok())
    {
        dwa.dwaPlanner();
        ros::spin();
        //rate.sleep();
    }
    return 0;
}



