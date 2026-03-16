#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cmath>
#include <vector>
#include <string>

#include <mutex>

struct Pose2D {
  double x{0.0}, y{0.0}, theta{0.0};  // theta in radians
};

static inline void hermite_basis(double u,
                                 double &h00, double &h10, double &h01, double &h11)
{
  double u2 = u*u, u3 = u2*u;
  h00 =  2*u3 - 3*u2 + 1;
  h10 =    u3 - 2*u2 + u;
  h01 = -2*u3 + 3*u2;
  h11 =    u3 -   u2;
}

static inline double yawFromQuat(const geometry_msgs::Quaternion& q_msg)
{
  tf2::Quaternion q;
  tf2::fromMsg(q_msg, q);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  return yaw;
}

class ClampedSplineNode {
public:
  ClampedSplineNode(ros::NodeHandle& nh) : nh_(nh)
  {
    // Publishers
    array_pub_  = nh_.advertise<std_msgs::Float64MultiArray>("/cubic_array", 1, true);
    marker_pub_ = nh_.advertise<visualization_msgs::Marker>("/spline_marker", 1, true);
    com_marker_pub_ = nh_.advertise<visualization_msgs::Marker>("/com_spline", 1, true);

    // Params
    nh_.param("n_points", n_points_, 200);
    nh_.param("tangent_scale", tangent_scale_, 1.5);
    nh_.param<std::string>("frame_id", frame_id_, std::string("map"));

    nh_.param("join_eps", join_eps_, 0.05);
    // // Optional defaults (讓你一啟動就有東西可看；之後拉箭頭會覆蓋)
    // nh_.param("start_x", start_.x, 11.06);
    // nh_.param("start_y", start_.y, 11.92);
    // nh_.param("start_theta", start_.theta, M_PI/4.0);
    // nh_.param("goal_x", goal_.x, 12.07);
    // nh_.param("goal_y", goal_.y, 17.97);
    // nh_.param("goal_theta", goal_.theta, M_PI/2.0);

    // Subscribers (RViz arrows)
    // sub_initpose_ = nh_.subscribe("/initialpose", 1, &ClampedSplineNode::cbInitialPose, this);//在車子停在astar的終點時發布一個bool，/or 讓cubic訂閱最新astar_array計算末兩點姿態朝向，讓cubic訂閱當下位置並做規劃靠站
    sub_initpose_ = nh_.subscribe("/astar_array", 1, &ClampedSplineNode::cbInitialPose, this);
    // sub_initpose_ = nh_.subscribe("/array_topic", 1, &ClampedSplineNode::cbInitialPose, this);
    sub_goal_     = nh_.subscribe("/move_base_simple/goal", 1, &ClampedSplineNode::cbGoal, this);//直接訂閱發布的dockgoal
    // sub_goal_     = nh_.subscribe("/dockgoal", 1, &ClampedSplineNode::cbGoal, this);//直接訂閱發布的dockgoal

    sub_astar = nh_.subscribe("/astar_array", 1, &ClampedSplineNode::cbAstarArray, this);
    // 啟動先用 default param 畫一次（可選）
    publishSplineIfReady(true);
  }

private:
//   void cbInitialPose(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg)
//   {
//     // 如果你想強制 frame 一致，可檢查 msg->header.frame_id
//     start_.x = msg->pose.pose.position.x;
//     start_.y = msg->pose.pose.position.y;
//     start_.theta = yawFromQuat(msg->pose.pose.orientation);
//     got_start_ = true;

//     ROS_INFO("Start set from /initialpose: (%.3f, %.3f, %.3f rad) frame=%s",
//              start_.x, start_.y, start_.theta, msg->header.frame_id.c_str());

//     publishSplineIfReady(false);
//   }

  void cbAstarArray(const std_msgs::Float64MultiArrayConstPtr& msg)
  {
    const auto& d = msg->data;
    if (d.size() < 4 || d.size() % 2 != 0) {
        ROS_WARN("astar_array size invalid");
        return;
    }

    std::lock_guard<std::mutex> lk(mtx_);
    astar_points_ = d;
    got_astar_ = true;

    ROS_INFO("Received astar_array: %zu points", astar_points_.size()/2);
  }


  void cbInitialPose(const std_msgs::Float64MultiArrayConstPtr& msg)
  {
    const auto& d = msg->data;

    // 至少要兩個點
    if (d.size() < 4 || d.size() % 2 != 0) {
        ROS_WARN("mpc_waypoints size invalid");
        return;
    }

    size_t n = d.size() / 2;

    // 倒數第二點
    double x_prev = d[2*(n-2)];
    double y_prev = d[2*(n-2) + 1];

    // 最後一點
    double x_last = d[2*(n-1)];
    double y_last = d[2*(n-1) + 1];

    // 存位置
    start_.x = x_last;
    start_.y = y_last;

    // 算朝向
    double dx = x_last - x_prev;
    double dy = y_last - y_prev;

    if (std::hypot(dx, dy) > 1e-6)
        start_.theta = std::atan2(dy, dx);
    // 如果兩點太近就保留原本 theta（避免亂跳）
    got_start_ = true;
  }  


  void cbGoal(const geometry_msgs::PoseStamped::ConstPtr& msg)
  {
    goal_.x = msg->pose.position.x;
    goal_.y = msg->pose.position.y;
    goal_.theta = yawFromQuat(msg->pose.orientation);
    got_goal_ = true;

    ROS_INFO("Goal set from /move_base_simple/goal: (%.3f, %.3f, %.3f rad) frame=%s",
             goal_.x, goal_.y, goal_.theta, msg->header.frame_id.c_str());

    publishSplineIfReady(false);
  }

  void publishSplineIfReady(bool allow_defaults)
  {
    // allow_defaults=true：用 param 的 default 也可以畫（got_start_/goal 不一定要 true）
    if (!allow_defaults) {
      if (!got_start_ || !got_goal_) {
        ROS_WARN_THROTTLE(2.0, "Waiting for both start and goal from RViz arrows...");
        return;
      }
    }

    // ====== 建立 clamped spline（2D Hermite）======
    const double x0 = start_.x, y0 = start_.y;
    const double x1 = goal_.x,  y1 = goal_.y;

    double dx = x1 - x0, dy = y1 - y0;
    double dist = std::sqrt(dx*dx + dy*dy);
    if (dist < 1e-6) dist = 1.0;

    const double tx0 = std::cos(start_.theta) * tangent_scale_ * dist;
    const double ty0 = std::sin(start_.theta) * tangent_scale_ * dist;
    const double tx1 = std::cos(goal_.theta)  * tangent_scale_ * dist;
    const double ty1 = std::sin(goal_.theta)  * tangent_scale_ * dist;

    // ====== Float64MultiArray ======
    // std_msgs::Float64MultiArray arr;
    // arr.data.reserve((size_t)n_points_ * 2);
    std::vector<double> spline;
    spline.reserve((size_t)n_points_ * 2);

    // ====== Marker ======
    visualization_msgs::Marker mk;
    mk.header.frame_id = frame_id_;
    mk.header.stamp = ros::Time::now();
    mk.ns = "clamped_spline";
    mk.id = 0;
    mk.type = visualization_msgs::Marker::LINE_STRIP;
    mk.action = visualization_msgs::Marker::ADD;
    mk.pose.orientation.w = 1.0;
    mk.scale.x = 0.5;
    mk.color.r = 1.0;
    mk.color.g = 0.3;
    mk.color.b = 0.3;
    mk.color.a = 1.0;
    mk.points.reserve((size_t)n_points_);

    // ====== 取樣 ======
    for (int i = 0; i < n_points_; ++i) {
      double u = (n_points_ == 1) ? 0.0 : (double)i / (double)(n_points_ - 1);

      double h00, h10, h01, h11;
      hermite_basis(u, h00, h10, h01, h11);

      double x = h00*x0 + h10*tx0 + h01*x1 + h11*tx1;
      double y = h00*y0 + h10*ty0 + h01*y1 + h11*ty1;

    //   arr.data.push_back(x);
    //   arr.data.push_back(y);
      spline.push_back(x);
      spline.push_back(y);

      geometry_msgs::Point p;
      p.x = x; p.y = y; p.z = 0.0;
      mk.points.push_back(p);
    }

    // array_pub_.publish(arr);
    // marker_pub_.publish(mk);

    // ROS_INFO("Replanned & published spline: %d points (start=(%.2f,%.2f) goal=(%.2f,%.2f))",
    //          n_points_, start_.x, start_.y, goal_.x, goal_.y);

    // ====== 把 astar + spline 合併成一條 ======
    std::vector<double> combined;

    {
    std::lock_guard<std::mutex> lk(mtx_);

    if (got_astar_ && astar_points_.size() >= 4) {
        combined = astar_points_; // 先放 astar
    }
    }

    // 避免接點重複：如果 astar 最後一點跟 spline 第一點太近，就略過 spline 第一點
    size_t spline_start_idx = 0;
    if (combined.size() >= 2 && spline.size() >= 2) {
    double ax = combined[combined.size()-2];
    double ay = combined[combined.size()-1];
    double sx = spline[0];
    double sy = spline[1];
    if (std::hypot(ax - sx, ay - sy) < join_eps_) {
        spline_start_idx = 2;
    }
    }

    // 接上 spline
    combined.insert(combined.end(), spline.begin() + spline_start_idx, spline.end());

    visualization_msgs::Marker com;
    com.header.frame_id = frame_id_;
    com.header.stamp = ros::Time::now();
    com.ns = "combspline";
    com.id = 0;
    com.type = visualization_msgs::Marker::LINE_STRIP;
    com.action = visualization_msgs::Marker::ADD;
    com.pose.orientation.w = 1.0;
    com.scale.x = 0.3;
    com.color.r = 0.3;
    com.color.g = 0.3;
    com.color.b = 1.0;
    com.color.a = 1.0;
    com.points.reserve(combined.size() / 2);

    for (size_t i = 0; i + 1 < combined.size(); i += 2) {
        geometry_msgs::Point pc;
        pc.x = combined[i];
        pc.y = combined[i + 1];
        pc.z = 0.0;
        com.points.push_back(pc);
      }
    // ====== publish 合併後的 array ======
    std_msgs::Float64MultiArray arr;
    arr.data = std::move(combined);

    array_pub_.publish(arr);//整條路徑
    marker_pub_.publish(mk);
    com_marker_pub_.publish(com);

    ROS_INFO("Published combined path: astar=%s, total=%zu points",
            got_astar_ ? "yes" : "no",
            arr.data.size()/2);

  }

private:
    ros::NodeHandle nh_;

    ros::Publisher array_pub_;
    ros::Publisher marker_pub_;
    ros::Publisher com_marker_pub_;

    ros::Subscriber sub_initpose_;
    ros::Subscriber sub_goal_;

    ros::Subscriber sub_astar;
    std::vector<double> astar_points_;   // [x,y,x,y,...]
    bool got_astar_{false};
    std::mutex mtx_;
    double join_eps_{0.05}; 

    Pose2D start_, goal_;
    bool got_start_{false};
    bool got_goal_{false};

    int n_points_{200};
    double tangent_scale_{1.0};
    std::string frame_id_{"map"};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "clamped_spline_pub");
  ros::NodeHandle nh("~");

  ClampedSplineNode node(nh);

  ros::spin();
  return 0;
}
