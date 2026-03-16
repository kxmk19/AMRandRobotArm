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
nav_msgs::Path path_new;
double dist_wps = 0; 
int dist_id = 0, dist_num = 0;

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
    private_nh_.param<std::string>("save_filename",filename_,std::string("/home/syslab/nav/src/csv_data/astar_csv2_test2.csv")); //存成csv檔，默認filename_為"waypoint.csv"，發布話題名稱為/waypoint_saver/save_filename
    path_pose_sub = nh_.subscribe("/nav_path",100,&WaypointSaver::poseCallback,this);  
}

void WaypointSaver::poseCallback(const nav_msgs::PathConstPtr &msg)  //nav_msgs::PathConstPtr
{

    std::ofstream ofs (filename_.c_str(),std::ios::app); //ofstream輸出用。ios::app以追加的方式打開文件，所有输出附加在文件末尾。.c_str()將string轉成char。
    static bool recevice_once = false; //定義為false

    // 遍历输入消息中的所有位姿
    for (size_t i = 0; i < msg->poses.size(); ++i)
    {
      geometry_msgs::PoseStamped pose = msg->poses[i]; // 获取当前的PoseStamped
      path.poses.push_back(pose);                      // 将其添加到path.poses中

      //座標轉換形式xyz
      // pose_x = pose.pose.position.x; 
      // pose_y = pose.pose.position.y;
      // pose_z = pose.pose.position.z;

      // 計算相鄰路徑點的距離，找到距離0.25m，中間需要刪除多少個點(dist_num-1)
      // 表示astar_waypoint_vector_x[0] 與 [dist_num]， 距離小於0.25m， 但[dist_num+1]距離超過0.25m
      // [0] 與 [dist_num] 中間間隔 dist_num-1 個點
      if( i > 0)
      {
          double dist_astar_wp = sqrt(pow(msg->poses[i].pose.position.x - msg->poses[i-1].pose.position.x , 2)+
                                      pow(msg->poses[i].pose.position.y - msg->poses[i-1].pose.position.y , 2));
          if(dist_wps < 0.25)
          {
              dist_wps += dist_astar_wp;
              dist_id = i;
              dist_num = i - 1;
          }
      }

    }

    for (size_t j = 0; j < path.poses.size(); j+=dist_num)
    {
      geometry_msgs::PoseStamped pose_new;
      pose_new.pose.position.x = path.poses[j].pose.position.x;
      pose_new.pose.position.y = path.poses[j].pose.position.y;
      pose_new.pose.position.z = path.poses[j].pose.position.z;
      path_new.poses.push_back(pose_new);

      if(!recevice_once) //bool為false 則符合條件
      {
        ofs << "x,y,z"<< std::endl;  
        ofs << pose_new.pose.position.x << "," << pose_new.pose.position.y << "," << pose_new.pose.position.z << std::endl;   
        recevice_once = true;
      }
      else
      {
        ofs << pose_new.pose.position.x << "," << pose_new.pose.position.y << "," << pose_new.pose.position.z << std::endl;   
        //ROS_INFO("receive once"); //終端顯示
      }

    } 

}


int main(int argc ,char **argv )
{
    ros::init (argc,argv,"astar_csv2"); //初始化
    ROS_INFO("astar_csv start~~"); //終端顯示
    WaypointSaver ws; //呼叫class WaypointSaver
    ros::spin();
    return 0;
}