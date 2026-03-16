// // file: src/dwa_ros_node.cpp

// #include <ros/ros.h>
// #include <nav_msgs/Path.h>
// #include <nav_msgs/Odometry.h>
// #include <geometry_msgs/PoseStamped.h>
// #include <tf/transform_broadcaster.h>

// #include "amr_sim/dwa.h"   // 用你原本的 dwa.h / dwa.cpp

// int main(int argc, char** argv)
// {
//     ros::init(argc, argv, "dwa_demo_node");
//     ros::NodeHandle nh;

//     // 發佈走過的路徑、預測軌跡與里程計
//     ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("dwa_path", 1, true);
//     ros::Publisher pred_path_pub = nh.advertise<nav_msgs::Path>("dwa_predicted_path", 1);  // ⭐ 新增：預測軌跡
//     ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 1);

//     tf::TransformBroadcaster tf_broadcaster;

//     // ====== DWA 參數 ======
//     double dt = 0.1; // 采樣時間
//     double v_min = -0.5, v_max = 1.0;
//     double w_min = -40 * PI / 180.0, w_max = 40 * PI / 180.0;
//     double predict_time = 3.0;
//     double a_vmax = 0.2, a_wmax = 40 * PI / 180.0;
//     double v_sample = 0.01, w_sample = 0.1 * PI / 180.0;
//     double alpha = 0.15, beta = 1.0, gamma = 1.0;
//     double radius = 1.0;
//     double judge_distance = 10.0;

//     DWA dwa(dt, v_min, v_max, w_min, w_max,
//             predict_time, a_vmax, a_wmax,
//             v_sample, w_sample,
//             alpha, beta, gamma,
//             radius, judge_distance);

//     // 狀態量 [x, y, yaw, v, w]
//     VectorXd state(5);
//     state << 0.0, 0.0, PI / 8.0, 0.0, 0.0;

//     // 目標點
//     Vector2d goal(10.0, 10.0);

//     // 先不要障礙物（空 vector 即可）
//     std::vector<Vector2d> obstacle;

//     // 用來在 RViz 畫出走過的軌跡
//     nav_msgs::Path path_msg;
//     path_msg.header.frame_id = "odom";

//     ros::Rate rate(1.0 / dt);

//     while (ros::ok())
//     {
//         ros::Time now = ros::Time::now();

//         // ===== 1. 用 DWA 算下一步的控制量與「預測最佳軌跡」 =====
//         std::pair<std::vector<double>, std::vector<VectorXd>> res =
//             dwa.dwaControl(state, goal, obstacle);

//         std::vector<double> control = res.first;              // [v, w]
//         std::vector<VectorXd>& pred_traj = res.second;        // ⭐ 預測軌跡（未來 predict_time 內）

//         double v = control[0];
//         double w = control[1];

//         // ===== 1.5 發佈 DWA 預測的最佳軌跡（nav_msgs/Path） =====
//         nav_msgs::Path pred_path_msg;
//         pred_path_msg.header.stamp = now;
//         pred_path_msg.header.frame_id = "odom";

//         for (const auto& s : pred_traj)
//         {
//             geometry_msgs::PoseStamped ps;
//             ps.header.stamp = now;
//             ps.header.frame_id = "odom";

//             ps.pose.position.x = s(0);
//             ps.pose.position.y = s(1);
//             ps.pose.position.z = 0.0;
//             ps.pose.orientation = tf::createQuaternionMsgFromYaw(s(2));

//             pred_path_msg.poses.push_back(ps);
//         }

//         pred_path_pub.publish(pred_path_msg);

//         // ===== 2. 用運動學模型更新機器人狀態（實際採用 v, w 前進） =====
//         std::vector<double> u = {v, w};
//         state = dwa.kinematicModel(state, u, dt);

//         double x = state(0);
//         double y = state(1);
//         double yaw = state(2);

//         // ===== 3. 發 TF: odom -> base_link =====
//         geometry_msgs::TransformStamped odom_tf;
//         odom_tf.header.stamp = now;
//         odom_tf.header.frame_id = "odom";
//         odom_tf.child_frame_id = "base_link";
//         odom_tf.transform.translation.x = x;
//         odom_tf.transform.translation.y = y;
//         odom_tf.transform.translation.z = 0.0;
//         odom_tf.transform.rotation = tf::createQuaternionMsgFromYaw(yaw);
//         tf_broadcaster.sendTransform(odom_tf);

//         // ===== 4. 發 Odometry =====
//         nav_msgs::Odometry odom_msg;
//         odom_msg.header.stamp = now;
//         odom_msg.header.frame_id = "odom";
//         odom_msg.child_frame_id = "base_link";

//         odom_msg.pose.pose.position.x = x;
//         odom_msg.pose.pose.position.y = y;
//         odom_msg.pose.pose.position.z = 0.0;
//         odom_msg.pose.pose.orientation = odom_tf.transform.rotation;

//         odom_msg.twist.twist.linear.x = state(3);
//         odom_msg.twist.twist.angular.z = state(4);

//         odom_pub.publish(odom_msg);

//         // ===== 5. 累積實際走過的 Path，讓 RViz 畫出歷史路徑 =====
//         geometry_msgs::PoseStamped pose_stamped;
//         pose_stamped.header = odom_msg.header;
//         pose_stamped.pose = odom_msg.pose.pose;

//         path_msg.header.stamp = now;
//         path_msg.poses.push_back(pose_stamped);
//         path_pub.publish(path_msg);

//         // ===== 6. 終止條件：到達目標點附近就停 =====
//         double dist_to_goal = (state.head(2) - goal).norm();
//         if (dist_to_goal <= radius)
//         {
//             ROS_INFO("Goal reached. dist = %f", dist_to_goal);
//             break;
//         }

//         ros::spinOnce();
//         rate.sleep();
//     }

//     ROS_INFO("DWA demo node finished.");
//     return 0;
// }

// file: src/dwa_ros_node.cpp

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h> 
#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/transform_broadcaster.h>
#include <visualization_msgs/Marker.h>   // ⭐ 新增：用來可視化障礙物

#include "code/dwa.h"   // 用你原本的 dwa.h / dwa.cpp

// #include "obstacle_detector/obstacle_tracker.h"
#include <obstacle_detector/Obstacles.h>//看要不要放進避障的package裡面
#include <mutex>
std::vector<Eigen::Vector2d> g_obstacles_odom;
std::mutex g_obs_mtx;

// 你希望 DWA 使用的固定座標系
static const std::string kDwaFrame = "odom";

void obstaclesCallback(const obstacle_detector::Obstacles::ConstPtr& msg,
                       tf2_ros::Buffer* tf_buffer)
{
  std::vector<Eigen::Vector2d> tmp;
  tmp.reserve(msg->circles.size());

  const std::string src_frame = msg->header.frame_id.empty() ? kDwaFrame : msg->header.frame_id;

  // 如果本來就是 odom，就不用轉
  if (src_frame == kDwaFrame)
  {
    for (const auto& c : msg->circles)
      tmp.emplace_back(c.center.x, c.center.y);
  }
  else
  {
    // 把每個 obstacle 點從 src_frame -> odom
    for (const auto& c : msg->circles)
    {
      geometry_msgs::PointStamped p_in, p_out;
      p_in.header = msg->header;  // 用原本 timestamp + frame
      p_in.point.x = c.center.x;
      p_in.point.y = c.center.y;
      p_in.point.z = 0.0;

      try
      {
        // timeout 0.1s 你可依頻率調整
        auto tf = tf_buffer->lookupTransform(kDwaFrame, src_frame, p_in.header.stamp, ros::Duration(0.1));
        tf2::doTransform(p_in, p_out, tf);

        tmp.emplace_back(p_out.point.x, p_out.point.y);
      }
      catch (const tf2::TransformException& ex)
      {
        ROS_WARN_THROTTLE(1.0, "TF transform failed (%s -> %s): %s",
                          src_frame.c_str(), kDwaFrame.c_str(), ex.what());
        // 這顆點轉不到就跳過，避免把錯誤資料丟進 DWA
        continue;
      }
    }
  }

  // 更新共享障礙物（odom frame）
  {
    std::lock_guard<std::mutex> lock(g_obs_mtx);
    g_obstacles_odom.swap(tmp);
  }
}


int main(int argc, char** argv)
{
    ros::init(argc, argv, "dwa_demo_node");
    ros::NodeHandle nh;

    tf2_ros::Buffer tf_buffer;
    tf2_ros::TransformListener tf_listener(tf_buffer);

// 如果你 launch remap tracked_obstacles -> obstacles，那就訂閱 "obstacles"
    ros::Subscriber obs_sub = nh.subscribe<obstacle_detector::Obstacles>("obstacles", 1, boost::bind(obstaclesCallback, _1, &tf_buffer));


    // 發佈走過的路徑、預測軌跡與里程計
    ros::Publisher path_pub = nh.advertise<nav_msgs::Path>("dwa_path", 1, true);
    ros::Publisher pred_path_pub = nh.advertise<nav_msgs::Path>("dwa_predicted_path", 1);
    ros::Publisher odom_pub = nh.advertise<nav_msgs::Odometry>("odom", 1);

    // ⭐ 新增：障礙物可視化
    ros::Publisher obstacle_marker_pub = nh.advertise<visualization_msgs::Marker>("dwa_obstacles", 1);

    tf::TransformBroadcaster tf_broadcaster;

    // ====== DWA 參數 ======
    double dt = 0.1; // 采樣時間
    double v_min = -0.5, v_max = 1.0;
    double w_min = -40 * PI / 180.0, w_max = 40 * PI / 180.0;
    double predict_time = 3.0;
    double a_vmax = 0.2, a_wmax = 40 * PI / 180.0;
    double v_sample = 0.01, w_sample = 0.1 * PI / 180.0;
    double alpha = 0.15, beta = 1.0, gamma = 1.0;
    double radius = 1.0;
    double judge_distance = 10.0;

    DWA dwa(dt, v_min, v_max, w_min, w_max,
            predict_time, a_vmax, a_wmax,
            v_sample, w_sample,
            alpha, beta, gamma,
            radius, judge_distance);

    // 狀態量 [x, y, yaw, v, w]
    VectorXd state(5);
    state << 0.0, 0.0, PI / 8.0, 0.0, 0.0;

    // 目標點
    Vector2d goal(10.0, 10.0);

    // ⭐ 有障礙物：在 odom frame 下放幾顆靜態障礙物
    std::vector<Vector2d> obstacle;
    obstacle.emplace_back(4.0, 4.0);
    obstacle.emplace_back(6.0, 4.0);
    obstacle.emplace_back(8.0, 6.0);

    // 用來在 RViz 畫出走過的軌跡
    nav_msgs::Path path_msg;
    path_msg.header.frame_id = "odom";


    ros::Rate rate(1.0 / dt);

    while (ros::ok())
    {
        ros::Time now = ros::Time::now();

        // ===== 1. 用 DWA 算下一步的控制量與「預測最佳軌跡」 =====
        // std::pair<std::vector<double>, std::vector<VectorXd>> res =
        //     dwa.dwaControl(state, goal, obstacle);

        std::vector<Eigen::Vector2d> obstacle_local;
        {
          std::lock_guard<std::mutex> lock(g_obs_mtx);
          obstacle_local = g_obstacles_odom;
        }
        
        // 直接用 odom frame 的障礙物餵 DWA
        auto res = dwa.dwaControl(state, goal, obstacle_local);
            

        std::vector<double> control = res.first;              // [v, w]
        std::vector<VectorXd>& pred_traj = res.second;        // 預測軌跡（未來 predict_time 內）

        double v = control[0];
        double w = control[1];

        // ===== 1.2 發佈 DWA 預測的最佳軌跡（nav_msgs/Path） =====
        nav_msgs::Path pred_path_msg;
        pred_path_msg.header.stamp = now;
        pred_path_msg.header.frame_id = "odom";

        for (const auto& s : pred_traj)
        {
            geometry_msgs::PoseStamped ps;
            ps.header.stamp = now;
            ps.header.frame_id = "odom";

            ps.pose.position.x = s(0);
            ps.pose.position.y = s(1);
            ps.pose.position.z = 0.0;
            ps.pose.orientation = tf::createQuaternionMsgFromYaw(s(2));

            pred_path_msg.poses.push_back(ps);
        }

        pred_path_pub.publish(pred_path_msg);

        // ===== 1.3 發佈障礙物 Marker（紅色球） =====
        visualization_msgs::Marker obstacle_marker;
        obstacle_marker.header.stamp = now;
        obstacle_marker.header.frame_id = "odom";
        obstacle_marker.ns = "dwa_obstacles";
        obstacle_marker.id = 0;
        obstacle_marker.type = visualization_msgs::Marker::SPHERE_LIST;
        obstacle_marker.action = visualization_msgs::Marker::ADD;

        // 球的大小（直徑），約等於機器人半徑 * 2
        double obstacle_diameter = radius * 2.0;
        obstacle_marker.scale.x = obstacle_diameter;
        obstacle_marker.scale.y = obstacle_diameter;
        obstacle_marker.scale.z = 0.2;   // z 可以薄一點，當作平面上的圓盤

        obstacle_marker.color.r = 1.0;
        obstacle_marker.color.g = 0.0;
        obstacle_marker.color.b = 0.0;
        obstacle_marker.color.a = 0.8;   // 透明度

        obstacle_marker.lifetime = ros::Duration(0.0);  // 持續存在，直到被覆蓋

        // 將每一顆障礙物座標加入 points
        // for (const auto& obs : obstacle)
        // {
        //     geometry_msgs::Point p;
        //     p.x = obs(0);
        //     p.y = obs(1);
        //     p.z = 0.0;
        //     obstacle_marker.points.push_back(p);
        // }

        for (const auto& obs : obstacle_local)
        {
          geometry_msgs::Point p;
          p.x = obs(0);
          p.y = obs(1);
          p.z = 0.0;
          obstacle_marker.points.push_back(p);
        }


        obstacle_marker_pub.publish(obstacle_marker);

        // ===== 2. 用運動學模型更新機器人狀態（實際採用 v, w 前進） =====
        std::vector<double> u = {v, w};
        state = dwa.kinematicModel(state, u, dt);

        double x = state(0);
        double y = state(1);
        double yaw = state(2);

        // ===== 3. 發 TF: odom -> base_link =====
        geometry_msgs::TransformStamped odom_tf;
        odom_tf.header.stamp = now;
        odom_tf.header.frame_id = "odom";
        odom_tf.child_frame_id = "base_link";
        odom_tf.transform.translation.x = x;
        odom_tf.transform.translation.y = y;
        odom_tf.transform.translation.z = 0.0;
        odom_tf.transform.rotation = tf::createQuaternionMsgFromYaw(yaw);
        tf_broadcaster.sendTransform(odom_tf);

        // ===== 4. 發 Odometry =====
        nav_msgs::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link";

        odom_msg.pose.pose.position.x = x;
        odom_msg.pose.pose.position.y = y;
        odom_msg.pose.pose.position.z = 0.0;
        odom_msg.pose.pose.orientation = odom_tf.transform.rotation;

        odom_msg.twist.twist.linear.x = state(3);
        odom_msg.twist.twist.angular.z = state(4);

        odom_pub.publish(odom_msg);

        // ===== 5. 累積實際走過的 Path，讓 RViz 畫出歷史路徑 =====
        geometry_msgs::PoseStamped pose_stamped;
        pose_stamped.header = odom_msg.header;
        pose_stamped.pose = odom_msg.pose.pose;

        path_msg.header.stamp = now;
        path_msg.poses.push_back(pose_stamped);
        path_pub.publish(path_msg);

        // ===== 6. 終止條件：到達目標點附近就停 =====
        double dist_to_goal = (state.head(2) - goal).norm();
        if (dist_to_goal <= radius)
        {
            ROS_INFO("Goal reached. dist = %f", dist_to_goal);
            break;
        }

        ros::spinOnce();
        rate.sleep();
    }

    ROS_INFO("DWA demo node finished.");
    return 0;
}

//rosrun tf2_ros static_transform_publisher 0 0 0 0 0 0 map odom