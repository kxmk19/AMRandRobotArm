#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Pose.h>
#include <fstream>
#include "nav_msgs/Odometry.h"  
#include "nav_msgs/Path.h"


geometry_msgs::Pose pose;  //定義變數pose，格式為geometry_msgs
double pose_x = 0;
double pose_y = 0;
double pose_z = 0;
nav_msgs::Path path;

class WaypointSaver 
{
    public:
        WaypointSaver();  //函數WaypointSaver
    
    private:
    void poseCallback(const nav_msgs::PathConstPtr &msg);

    //handle
    ros::NodeHandle nh_;         //話題命名空間為，topic名稱。全局命名空間
    ros::NodeHandle private_nh_; //("~")，話題命名空間為，node，/topic。局部命名空間，launch中 <param name="xxx" value="xx" />
    
    //publisher
    
    //subscriber
    //訂閱者
    ros::Subscriber path_pose_sub;

    std::string filename_;
};

WaypointSaver::WaypointSaver() :private_nh_("~")
{
    private_nh_.param<std::string>("save_filename",filename_,std::string("/home/syslab/nav/src/csv_data/astar_csv_test2.csv")); //存成csv檔，默認filename_為"waypoint.csv"，發布話題名稱為/waypoint_saver/save_filename
    path_pose_sub = nh_.subscribe("/nav_path",100,&WaypointSaver::poseCallback,this);  
}

void WaypointSaver::poseCallback(const nav_msgs::PathConstPtr &msg)  //nav_msgs::PathConstPtr
{

    std::ofstream ofs (filename_.c_str(),std::ios::app); //ofstream輸出用。ios::app以追加的方式打開文件，所有输出附加在文件末尾。.c_str()將string轉成char。
    static bool recevice_once = false; //定義為false
    // path.poses.push_back(msg) ;
    // 遍历输入消息中的所有位姿
    for (size_t i = 0; i < msg->poses.size(); ++i)
    {
      geometry_msgs::PoseStamped pose = msg->poses[i]; // 获取当前的PoseStamped
      path.poses.push_back(pose);                      // 将其添加到path.poses中

      //座標轉換形式xyz
      pose_x = pose.pose.position.x; 
      pose_y = pose.pose.position.y;
      pose_z = pose.pose.position.z;

      if(!recevice_once) //bool為false 則符合條件
      {
        ofs << "x,y,z"<< std::endl;  
        ofs << pose_x << "," << pose_y << "," << pose_z << std::endl;   
        recevice_once = true;
      }
      else
      {
        ofs << pose_x << "," << pose_y << "," << pose_z << std::endl;  
        //ROS_INFO("receive once"); //終端顯示
      }

    }

}


int main(int argc ,char **argv )
{
    ros::init (argc,argv,"astar_csv"); //初始化
    ROS_INFO("astar_csv start~~"); //終端顯示
    WaypointSaver ws; //呼叫class WaypointSaver
    ros::spin();
    return 0;
}