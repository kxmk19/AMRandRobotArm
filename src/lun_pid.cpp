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

//Publisher
//ros::Publisher cte_pub;
//ros::Publisher heading_angle_pub;
ros::Publisher state_pub;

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
double yaw_from_ndt = 0, pitch_from_ndt = 0;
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


std_msgs::Float64 pid_data ;

//寫csv file使用
std::string filename_;

// void current_pose_callback(const nav_msgs::OdometryConstPtr &msg)              //0.1 secound update once
void current_pose_callback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &msg)              //0.1 secound update once

{
    amcl_pose_x = msg->pose.pose.position.x;                                     // current vehicle x point
    amcl_pose_y = msg->pose.pose.position.y;                                     // current vehicle y point 
    // current_z = msg->pose.pose.position.z;

    tf::Quaternion q(msg->pose.pose.orientation.x,
                     msg->pose.pose.orientation.y,
                     msg->pose.pose.orientation.z,
                     msg->pose.pose.orientation.w);   // get quaternion
    tf::Matrix3x3 m(q);                                                  // quaternion transform to 3*3matrix
    m.getRPY(roll,pitch,yaw);
    current_x = amcl_pose_x + (dx * cos(yaw));
    current_y = amcl_pose_y + (dx * sin(yaw));
  if(yaw < 0){ yaw = M_PI + M_PI + yaw; }

  yaw_from_ndt = yaw;                   // 定位的 yaw angle
  pitch_from_ndt = pitch;

}
float P_cte = 0 , I_cte = 0 , D_cte = 0 , old_P_cte = 0 , PID_cte = 0;
float P_epsi = 0 , I_epsi = 0 , D_epsi = 0 , old_P_epsi = 0 , PID_epsi = 0;

float pid_solve(float cte, float epsi){
  float kp = 30 , ki = 0 , kd = 1;//0.6

  /*cross track part*/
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
  return PID;
}

void local_waypoint_callback(const std_msgs::Float64MultiArrayConstPtr &msg)
{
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
        
        xvals[i] = x_shift * cos(-yaw_from_ndt) - y_shift * sin(-yaw_from_ndt);   // x_direction error in vehicle coordinates
        yvals[i] = x_shift * sin(-yaw_from_ndt) + y_shift * cos(-yaw_from_ndt);   // y_direction error in vehicle coordinates  

    } 

    auto cross_coeffs =  polyfit(xvals , yvals , 3);                      // 3 degree ploy fitting
    
    cte = -cross_coeffs[0];
    epsi_cross = -atan(cross_coeffs[1]);                                  // take the cofficient of the linear term(curve x direction change rate)

    if(cte > 0.8){ cte = 0.8; }
    if(cte < -0.8){ cte = -0.8; }
    if(epsi_cross > 0.785){ epsi_cross = 0.785; }
    if(epsi_cross < -0.785){ epsi_cross = -0.785; }

    float state = pid_solve(8 * cte , 8 * epsi_cross);

    pid_data.data = state;

    state_pub.publish(pid_data);
    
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
    ros::init(argc, argv, "lun_pid_orig");  
    ros::NodeHandle n;
    ros::NodeHandle private_nh_;

    ROS_INFO("lun_pid_start");

    private_nh_.param<std::string>("save_filename",filename_,std::string("/home/alpaca/nav/src/csv_data/test_pid_amr_1209_L2_P30_D1_0.csv"));

    state_pub = n.advertise<std_msgs::Float64>("pid_topic",1000);

    ros::Subscriber ndt_pose_sub  =n.subscribe("/amcl_pose", 1000, current_pose_callback);
    ros::Subscriber local_path_sub  =n.subscribe("/mpc_waypoints", 1000, local_waypoint_callback);

    ros::spin();
    return 0;

}
