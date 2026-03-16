#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/Point.h>
#include <cmath>
#include <vector>

struct Pose2D {
  double x, y, theta;  // theta in radians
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

static inline void hermite_basis_d(double u,
                                   double &h00d, double &h10d, double &h01d, double &h11d)
{
  double u2 = u*u;
  h00d =  6*u2 - 6*u;
  h10d =  3*u2 - 4*u + 1;
  h01d = -6*u2 + 6*u;
  h11d =  3*u2 - 2*u;
}

int main(int argc, char** argv)
{
  ros::init(argc, argv, "clamped_spline_pub");
  ros::NodeHandle nh("~");

  // === 你要的 array_topic 格式 ===
  ros::Publisher array_pub =
      nh.advertise<std_msgs::Float64MultiArray>("/cubic_array", 1, true);

  // === RViz 顯示用：Marker LINE_STRIP ===
  ros::Publisher marker_pub =
      nh.advertise<visualization_msgs::Marker>("/spline_marker", 1, true);

  // ====== 參數（你可用 rosparam 改）======
  Pose2D start, goal;
  nh.param("start_x", start.x, 0.0);
  nh.param("start_y", start.y, 0.0);
  nh.param("start_theta", start.theta, 0.0);  // radians

  nh.param("goal_x", goal.x, 5.0);
  nh.param("goal_y", goal.y, 3.0);
  nh.param("goal_theta", goal.theta, M_PI/2.0); // radians

  int n_points;
  nh.param("n_points", n_points, 200);

  double tangent_scale;
  nh.param("tangent_scale", tangent_scale, 1.0);

  std::string frame_id;
  nh.param<std::string>("frame_id", frame_id, std::string("map"));

  // ====== 建立 clamped spline（2D Hermite）======
  // P0, P1
  double x0 = start.x, y0 = start.y;
  double x1 = goal.x,  y1 = goal.y;

  // distance 用來決定切向量長度
  double dx = x1 - x0, dy = y1 - y0;
  double dist = std::sqrt(dx*dx + dy*dy);
  if (dist < 1e-6) dist = 1.0;

  // T0, T1 (端點斜率/切向量)
  double tx0 = std::cos(start.theta) * tangent_scale * dist;
  double ty0 = std::sin(start.theta) * tangent_scale * dist;
  double tx1 = std::cos(goal.theta)  * tangent_scale * dist;
  double ty1 = std::sin(goal.theta)  * tangent_scale * dist;

  // ====== 組 array_topic（Float64MultiArray）======
  std_msgs::Float64MultiArray arr;
  arr.data.clear();
  arr.data.reserve((size_t)n_points * 2);

  // ====== 組 Marker（RViz LINE_STRIP）======
  visualization_msgs::Marker mk;
  mk.header.frame_id = frame_id;
  mk.ns = "clamped_spline";
  mk.id = 0;
  mk.type = visualization_msgs::Marker::LINE_STRIP;
  mk.action = visualization_msgs::Marker::ADD;
  mk.pose.orientation.w = 1.0;
  mk.scale.x = 0.2;            // 線寬（m）
  mk.color.r = 1.0;
  mk.color.g = 0.3;
  mk.color.b = 0.3;
  mk.color.a = 1.0;
  mk.points.clear();
  mk.points.reserve((size_t)n_points);

  // ====== 取樣 u ∈ [0,1] ======
  for (int i = 0; i < n_points; ++i) {
    double u = (n_points == 1) ? 0.0 : (double)i / (double)(n_points - 1);

    double h00, h10, h01, h11;
    hermite_basis(u, h00, h10, h01, h11);

    double x = h00*x0 + h10*tx0 + h01*x1 + h11*tx1;
    double y = h00*y0 + h10*ty0 + h01*y1 + h11*ty1;

    // array_topic: [x0,y0,x1,y1,...]
    arr.data.push_back(x);
    arr.data.push_back(y);

    // marker points
    geometry_msgs::Point p;
    p.x = x; p.y = y; p.z = 0.0;
    mk.points.push_back(p);
  }

  // ====== 發一次（latch=true，所以 RViz 後開也看得到）======
  ros::Time stamp = ros::Time::now();
  arr.layout.dim.clear(); // 不用也行
  mk.header.stamp = stamp;

  array_pub.publish(arr);
  marker_pub.publish(mk);

  ROS_INFO("Published spline: %d points. Topics: /array_topic, /spline_marker", n_points);

  ros::spin();
  return 0;
}
