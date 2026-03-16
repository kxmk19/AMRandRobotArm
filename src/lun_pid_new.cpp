#include "ros/ros.h"
#include "std_msgs/String.h"
#include "std_msgs/Float64MultiArray.h"
#include <std_msgs/Float64.h>
#include <fstream>
#include <sensor_msgs/Imu.h>
#include <math.h>
#include <geometry_msgs/PoseWithCovariance.h>
#include <geometry_msgs/PoseStamped.h>
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include <tf/tf.h>
#include <std_msgs/Bool.h>
#include <Eigen/Core>
#include <Eigen/QR>
#include "visualization_msgs/MarkerArray.h"
#include "nav_msgs/Odometry.h"  
#include <tf/transform_listener.h>

#include <std_msgs/Int8.h>

//Publisher
//ros::Publisher cte_pub;
//ros::Publisher heading_angle_pub;
ros::Publisher state_pub;
ros::Publisher pose_pub;
ros::Publisher aligning_pub;

constexpr double pi() { return M_PI; }
double rad2deg(double x) { return x * 180 / pi(); }


Eigen::VectorXd polyfit(Eigen::VectorXd x_vecs,Eigen::VectorXd y_vecs,int order){
  assert(x_vecs.size() == y_vecs.size());
  assert(order >=1 && order <= x_vecs.size()-1);
  Eigen::MatrixXd A(x_vecs.size(),order+1);
  
  for(int i = 0; i < x_vecs.size();i++){ A(i,0) = 1.0; } //let the elements values in first coloumn be all one  
  for(int j = 0;j < x_vecs.size();j++){
    for(int i = 0; i < order ;i++){ A(j,i+1) = A(j,i) * x_vecs(j); }
  }
  auto Q = A.householderQr();
  auto result = Q.solve(y_vecs);
  return result;
}

//void current_pose_callback
double current_x = 0, current_y = 0, current_z = 0;
double yaw_from_ndt = 0, pitch_from_ndt = 0, raw_yaw = 0;
double roll = 0,pitch = 0,yaw = 0;

//void local_waypoint_callback
std::vector <double> local_path_x;
std::vector <double> local_path_y;
double x_shift = 0;
double y_shift = 0;
float cte = 0;
float epsi_cross = 0;
float epsi_cross_rate = 0;
float epsi_cross_accel = 0;

double amcl_pose_x;  //定義變數，用於存取數據
double amcl_pose_y;
const double dx = -0.6; // 假設車輛中心在光達後方
const double dy = 0.0;
const double dz = 0.0;

// int dir = 1;

//20241230
ros::Time last_amcl_time;    // 保存 AMCL 位姿的最後更新時間
//double vehicle_speed = 0.0;
bool amcl_pose_received = false;

std_msgs::Float64 pid_data ;

//寫csv file使用
std::string filename_;

// void current_pose_callback(const nav_msgs::OdometryConstPtr &msg)              //0.1 secound update once
void current_pose_callback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &msg)              //0.1 secound update once
{
    last_amcl_time = ros::Time::now();

    amcl_pose_x = msg->pose.pose.position.x;                                     // current vehicle x point
    amcl_pose_y = msg->pose.pose.position.y;                                     // current vehicle y point 
    // current_z = msg->pose.pose.position.z;

    tf::Quaternion q(msg->pose.pose.orientation.x,
                     msg->pose.pose.orientation.y,
                     msg->pose.pose.orientation.z,
                     msg->pose.pose.orientation.w);   // get quaternion
    tf::Matrix3x3 m(q);                                                  // quaternion transform to 3*3matrix
    m.getRPY(roll,pitch,raw_yaw);
    current_x = amcl_pose_x + (dx * cos(raw_yaw));
    current_y = amcl_pose_y + (dx * sin(raw_yaw));
    
    // if(dir<0){
    //   yaw = -raw_yaw;
    // }
    // else{
    //   yaw = raw_yaw;
    // }
    yaw = raw_yaw;
    
    if(yaw < 0){ yaw = M_PI + M_PI + yaw; }

    yaw_from_ndt = yaw;                   // 定位的 yaw angle
    ROS_INFO("📍 yaw_from_ndt %.2f ", yaw_from_ndt);
    pitch_from_ndt = pitch;

    amcl_pose_received = true;

}

//void speedcallback(const std_msgs::Float64::ConstPtr &msg) {
//    vehicle_speed = msg->data;
//
//    // 如果車速為零，表示車子停止
//    if (vehicle_speed == 0.0) {
//        ROS_WARN("Vehicle stopped, switching to TF for pose!");
//        amcl_pose_received = false;  // 車速為零，使用 TF
//    }
//    else {
//        // 車速不為零，使用 AMCL
//        amcl_pose_received = true;
//    }
//}

void update_pose_tf(){
  static tf::TransformListener listener;
  tf::StampedTransform transform;

  try{
    //listener.waitForTransform("map", "base_link", ros::Time(0), ros::Duration(0.1));
    listener.lookupTransform("map", "base_link", ros::Time(0), transform);

    amcl_pose_x = transform.getOrigin().x();
    amcl_pose_y = transform.getOrigin().y();

    tf::Quaternion q = transform.getRotation();
    tf::Matrix3x3 m(q);
    m.getRPY(roll, pitch, yaw);

    current_x = amcl_pose_x + (dx * cos(yaw));
    current_y = amcl_pose_y + (dx * sin(yaw));

    // yaw = raw_yaw;

    // yaw = raw_yaw;

    if(yaw < 0){ yaw = M_PI + M_PI + yaw; }

    yaw_from_ndt = yaw;                   // 定位的 yaw angle
    pitch_from_ndt = pitch;

    geometry_msgs::PoseWithCovarianceStamped pose_msg;
    pose_msg.header.stamp = ros::Time::now();
    pose_msg.header.frame_id = "map";
    pose_msg.pose.pose.position.x = current_x;
    pose_msg.pose.pose.position.y = current_y;
    pose_msg.pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw_from_ndt);
    pose_pub.publish(pose_msg);

  }catch (tf::TransformException &ex) {
        ROS_WARN("Failed to get transform: %s", ex.what());
    }
}
float P_cte = 0 , I_cte = 0 , D_cte = 0 , old_P_cte = 0 , PID_cte = 0;
float P_epsi = 0 , I_epsi = 0 , D_epsi = 0 , old_P_epsi = 0 , PID_epsi = 0;

float pid_solve(float cte, float epsi){
  float kp = 30 , ki = 0.1 , kd = 1;//10/0.1/0.5

  /*cross track part*/
  // if(dir<0){
  //     P_cte = -cte;
  // }
  // else{
  //   P_cte = cte;
  // }
  P_cte = cte;
  I_cte = I_cte + P_cte;
  D_cte = P_cte - old_P_cte;
  old_P_cte = P_cte;
  PID_cte = (kp * P_cte + ki * I_cte + kd * D_cte);
  /*heading angle part*/
  P_epsi = epsi;
  I_epsi = I_epsi + P_epsi;
  D_epsi = P_epsi - old_P_epsi;
  old_P_epsi = P_epsi;
  PID_epsi = (kp * P_epsi + ki * I_epsi + kd * D_epsi);

    float PID = (PID_cte + PID_epsi) / 2;
    if (PID > 70.0) PID = 70.0;
    if (PID < -70.0) PID = -70.0;
  return PID;
}

float pid_align_solve(float epsi)
{
    static float old_epsi = 0.0;
    float kpo = 5, kdo = 0.5;
    float P = epsi;
    float D = epsi - old_epsi;
    old_epsi = epsi;
    float PIDo = kpo * P + kdo * D;

    if (PIDo > 20.0) PIDo = 20.0;
    if (PIDo < -20.0) PIDo = -20.0;

    return PIDo;
}
std::vector<double> csv_path_x;
std::vector<double> csv_path_y;
bool is_aligning;
bool has_aligned = false;
double align_target_theta = 0.0;

// bool pause_flag = false;         // ← 新增
// bool prev_pause_flag = false;    // ← 新增

bool astar_path_bool = false;

void modeCallback(const std_msgs::Bool::ConstPtr& msg)
{
  astar_path_bool = msg->data;

  has_aligned = false;
  is_aligning = false;
}
bool stop_end_received = false;
bool pid_enable = false;
void stopEndCallback(const std_msgs::Bool::ConstPtr& msg)
{
    stop_end_received = msg->data;
    pid_enable = false;
}

// void pauseCallback(const std_msgs::Bool::ConstPtr& msg)
// {
//   pause_flag = msg->data;

//   // 邊緣偵測：剛從「暫停(True) → 恢復(False)」
//   if (prev_pause_flag && !pause_flag) {
//     has_aligned = false;
//     is_aligning = true;

//     // 若已經有路徑就立刻更新對齊目標角（用前兩點）
//     if (csv_path_x.size() >= 2) {
//       double dx = csv_path_x[1] - csv_path_x[0];
//       double dy = csv_path_y[1] - csv_path_y[0];
//       align_target_theta = atan2(dy, dx);
//       ROS_INFO("Resume → re-align to %.2f°", align_target_theta * 180.0 / M_PI);
//     }

//     // 立刻告知下游現在在對齊
//     std_msgs::Bool align_msg;
//     align_msg.data = is_aligning;
//     aligning_pub.publish(align_msg);
//   }

//   prev_pause_flag = pause_flag;
// }


void pathCallback(const std_msgs::Float64MultiArrayConstPtr &msg, bool is_astar)
{
    if (astar_path_bool != is_astar) return;

    if (has_aligned) return;
    csv_path_x.clear();
    csv_path_y.clear();

    for (size_t i = 0; i < msg->data.size(); i += 2)
    {
      csv_path_x.push_back(msg->data[i]);
      csv_path_y.push_back(msg->data[i + 1]);
    }

    if (csv_path_x.size() >= 2)
    {
        double dx = csv_path_x[1] - csv_path_x[0];
        double dy = csv_path_y[1] - csv_path_y[0];
        align_target_theta = atan2(dy, dx);
        // is_aligning = true;

        ROS_INFO("📍 initial pose %.2f ", align_target_theta * 180 / M_PI);
    }
}

// void pathCallback(const std_msgs::Float64MultiArrayConstPtr &msg, bool is_astar)
// {
//     if (astar_path_bool != is_astar) return;

//     // 判斷是否與上次路徑相同
//     static std::vector<double> last_path_flat;
//     if (msg->data == last_path_flat) {
//         return; // 若相同則不重啟對齊
//     }
//     last_path_flat = msg->data; // 記錄當前路徑資料

//     csv_path_x.clear();
//     csv_path_y.clear();

//     for (size_t i = 0; i < msg->data.size(); i += 2)
//     {
//         csv_path_x.push_back(msg->data[i]);
//         csv_path_y.push_back(msg->data[i + 1]);
//     }

//     if (csv_path_x.size() >= 2)
//     {
//         double dx = csv_path_x[1] - csv_path_x[0];
//         double dy = csv_path_y[1] - csv_path_y[0];
//         //ROS_INFO("🔍 dx = %.4f, dy = %.4f", dx, dy);
//         ROS_INFO("🧭 p0 = (%.2f, %.2f), p1 = (%.2f, %.2f), dx = %.2f, dy = %.2f",
//          csv_path_x[0], csv_path_y[0],
//          csv_path_x[1], csv_path_y[1],
//          dx, dy);

//         align_target_theta = atan2(dy, dx);

//         is_aligning = true;
//         has_aligned = false;

//         ROS_INFO("📍 Path changed, re-align to θ = %.2f°", align_target_theta * 180.0 / M_PI);
//     }
// }

// void initDirCallback(const std_msgs::Int8::ConstPtr& msg)
// {
//     dir = (msg->data >= 0) ? +1 : +1;
//     // ROS_INFO("Init direction set: dir=%d, vo=%.2f", dir);

// }


double normalize_angle(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}



void armCallback(const std_msgs::Bool::ConstPtr& msg)
{
    pid_enable = msg->data;

    if (pid_enable) {
        ROS_INFO("✅ Arm received = 1 → 開始計算誤差");
    } else {
        ROS_WARN("⏸ Arm received = 0 → 停止計算誤差");
        }
}

void local_waypoint_callback(const std_msgs::Float64MultiArrayConstPtr &msg)
{
    if (!pid_enable) {
        // Arm 沒收到，不進行誤差計算
        return;
    }
    local_path_x.clear();
    local_path_y.clear();
    
    for(size_t i = 0; i < msg->data.size();i+=2) {    //catch local path infomation
        local_path_x.emplace_back(msg->data[i]);
        local_path_y.emplace_back(msg->data[i+1]);
    }

    std:: cout << "local_path_x = " << local_path_x.size() <<std::endl;

    Eigen::VectorXd xvals(local_path_x.size());                               //transfer local_path x_point to size_D vectors 
    Eigen::VectorXd yvals(local_path_y.size());


    for(size_t i = 0;i < local_path_x.size(); i++ ){ 
        x_shift = local_path_x[i] - current_x;                                 // x_direction error in global coordinates
        y_shift = local_path_y[i] - current_y; 

        // if(dir<0){
        //   xvals[i] = -(x_shift * cos(-yaw_from_ndt) - y_shift * sin(-yaw_from_ndt));   // x_direction error in vehicle coordinates
        //   yvals[i] = -(x_shift * sin(-yaw_from_ndt) + y_shift * cos(-yaw_from_ndt));   // y_direction error in vehicle coordinates  
        // }
        // else{
        //   xvals[i] = x_shift * cos(-yaw_from_ndt) - y_shift * sin(-yaw_from_ndt);   // x_direction error in vehicle coordinates
        //   yvals[i] = x_shift * sin(-yaw_from_ndt) + y_shift * cos(-yaw_from_ndt);   // y_direction error in vehicle coordinates  

        // }
        
        xvals[i] = x_shift * cos(-yaw_from_ndt) - y_shift * sin(-yaw_from_ndt);   // x_direction error in vehicle coordinates
        yvals[i] = x_shift * sin(-yaw_from_ndt) + y_shift * cos(-yaw_from_ndt);   // y_direction error in vehicle coordinates  

    } 

    auto cross_coeffs =  polyfit(xvals , yvals , 3);                      // 3 degree ploy fitting
    
    cte = -cross_coeffs[0];
    // epsi_cross = -atan(cross_coeffs[1]);
    epsi_cross = normalize_angle(-atan(cross_coeffs[1]));                                  // take the cofficient of the linear term(curve x direction change rate)

    if(cte > 0.8){ cte = 0.8; }
    if(cte < -0.8){ cte = -0.8; }
    if(epsi_cross > 0.785){ epsi_cross = 0.785; }
    if(epsi_cross < -0.785){ epsi_cross = -0.785; }
    // if(epsi_cross > 0.8){ epsi_cross = 0.8; }
    // if(epsi_cross < -0.8){ epsi_cross = -0.8; }

    float state = pid_solve(8 * cte , 8 * epsi_cross);
    // float state = pid_solve(cte , epsi_cross);

    pid_data.data = state;

    if(is_aligning){
      double epsi_align = raw_yaw - align_target_theta;
      if(abs(epsi_align)>3.14){
        epsi_align = -epsi_align;
      }else{
        epsi_align = epsi_align;
      }
      // double epsi_align = align_target_theta - raw_yaw;
      // double epsi_align = atan2(sin(align_target_theta - raw_yaw), cos(align_target_theta - raw_yaw));
      ROS_INFO("theta: %.2f, target: %.2f, align_err: %.2f", raw_yaw, align_target_theta, epsi_align);
      pid_data.data = pid_align_solve(150*epsi_align);
      static int align_counter = 0;
      if (fabs(epsi_align) < 0.25) {
        align_counter++;
        if(align_counter>=5){
          is_aligning = false;
          has_aligned = true;
          align_counter = 0;
          ROS_INFO("finish alignnnnnnnnnnnnnnnnnnnnnnnnnnnnnnnnnnn!");
        }
        
      }else{
        align_counter = 0;
      }

    }else{
      pid_data.data = state;
    }

    state_pub.publish(pid_data);

    std_msgs::Bool align_msg;
    align_msg.data = is_aligning;
    aligning_pub.publish(align_msg);


    
    //紀錄
    std::ofstream ofs (filename_.c_str(),std::ios::app);
    static bool name = false;
    if(!name){
        ofs<<"cte,epsi_cross,epsi_cross_rate,epsi_cross_accel,pid_state,pitch,current_x,current_y,"
        <<std::endl;
        name = true;
    }else{
        ofs<<std::fixed<<std::setprecision(4)
        <<cte<<","<<epsi_cross<<","<<epsi_cross_rate<<","<<epsi_cross_accel<<","<<state<<","<<pitch_from_ndt<<","<<current_x<<","<<current_y
        <<std::endl;
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "pid_new_sim");  
    ros::NodeHandle n;
    ros::NodeHandle private_nh_;

    ROS_INFO("lun_pid_start");

    // private_nh_.param<std::string>("save_filename",filename_,std::string("/home/alpaca/nav/src/csv_data/pid0217_1.csv"));

    state_pub = n.advertise<std_msgs::Float64>("pid_topic",1000);
    pose_pub = n.advertise<geometry_msgs::PoseWithCovarianceStamped>("current_tf", 1000);
    aligning_pub = n.advertise<std_msgs::Bool>("/is_aligning", 10);

    ros::Subscriber ndt_pose_sub  =n.subscribe("/amcl_pose", 1000, current_pose_callback);
    // if(astar_path_bool){
    //   ros::Subscriber astar_path_sub  =n.subscribe("/astar_array", 1000, pathCallback);
    // }else{
    //   ros::Subscriber path_sub  =n.subscribe("/array_topic", 1000, pathCallback);
    // }
    // ros::Subscriber path_sub  =n.subscribe("/array_topic", 1000, pathCallback);
    // ros::Subscriber astar_path_sub  =n.subscribe("/astar_array", 1000, pathCallback);
    // if(astar_path_bool){has_aligned = false;}
    // ros::Subscriber init_dir_sub = n.subscribe("/init_dir", 1, initDirCallback);

    ros::Subscriber csv_path_sub = n.subscribe<std_msgs::Float64MultiArray>("/array_topic", 1000, boost::bind(pathCallback, _1, false));
    ros::Subscriber astar_path_sub = n.subscribe<std_msgs::Float64MultiArray>("/astar_array", 1000, boost::bind(pathCallback, _1, true));
  
    ros::Subscriber astar_bool_sub  =n.subscribe("/astarbool", 10, modeCallback);
    ros::Subscriber stop_end_sub = n.subscribe("true_stop", 1, stopEndCallback);
    // ros::Duration(5.0).sleep();
    // ros::Subscriber pause_sub = n.subscribe("/pause_motion", 10, pauseCallback);

    //ros::Subscriber speed_sub  =n.subscribe("/vehicle_speed", 1000, speedcallback);



    ros::Timer timer = n.createTimer(ros::Duration(0.1), [&](const ros::TimerEvent&){
      ros::Duration time_since_last_amcl = ros::Time::now() - last_amcl_time;

      if(amcl_pose_received && time_since_last_amcl < ros::Duration(1.0)){// 1 sec
        // ROS_INFO("Using AMCL Pose: [x: %f, y: %f], Yaw: %f (rad)", current_x, current_y, yaw_from_ndt);
      }else{
        update_pose_tf();//是這個在發tf
        // ROS_INFO("Using tf Pose: [x: %f, y: %f], Yaw: %f (rad)", current_x, current_y, yaw_from_ndt);
      }

    });
    ros::Subscriber arm_sub = n.subscribe("/pid_enable", 10, armCallback);


    ros::Subscriber local_path_sub  =n.subscribe("/mpc_waypoints", 1000, local_waypoint_callback);


    ros::spin();
    return 0;

}
