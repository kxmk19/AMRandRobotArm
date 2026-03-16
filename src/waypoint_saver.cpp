#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <fstream>
#include "nav_msgs/Odometry.h"  
geometry_msgs::Pose pose;  //定義變數pose，格式為geometry_msgs
//nav_msgs::Odometry pose;

class WaypointSaver 
{
    public:
        WaypointSaver();  //函數WaypointSaver
    
    private:
    void poseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &pose_msg); //函數poseCallback  //nav_msgs::OdometryConstPtr  //geometry_msgs::PoseStampedConstPtr 
    void outputprossing(geometry_msgs::Pose current_pose,double velocity); //函數outputprossing

    //handle
    ros::NodeHandle nh_;         //話題命名空間為，topic名稱。全局命名空間
    ros::NodeHandle private_nh_; //("~")，話題命名空間為，node，/topic。局部命名空間，launch中 <param name="xxx" value="xx" />
    
    //publisher
    
    //subscriber
    ros::Subscriber pose_sub_; //訂閱者
    ros::Subscriber ndt_pose_sub; 

    double interval_;//變數
    std::string filename_;
};

WaypointSaver::WaypointSaver() :private_nh_("~")
{
    private_nh_.param<std::string>("save_filename",filename_,std::string("/home/alpaca/20250617w2.5.csv")); //存成csv檔，默認filename_為"waypoint.csv"，發布話題名稱為/waypoint_saver/save_filename
    private_nh_.param<double> ("interval",interval_,0.2); //每隔一公尺取一點，默認interval_為1.0
    //pose_sub_ = nh_.subscribe("/ndt_pose",1000,&WaypointSaver::poseCallback,this);//訂閱，tpoic為/ndt_pose
    ndt_pose_sub = nh_.subscribe("/amcl_pose",100,&WaypointSaver::poseCallback,this);  
}

void WaypointSaver::poseCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr  &pose_msg)  //nav_msgs::OdometryConstPtr  //geometry_msgs::PoseStampedConstPtr
{
    //geometry_msgs::Pose pose = pose_msg->pose.pose;
    outputprossing(pose_msg-> pose.pose ,0);  //引用函數outputprossing，current_pose = pose ，velocity = 0
}

void  WaypointSaver::outputprossing(geometry_msgs::Pose current_pose, double velocity)
{
    std::ofstream ofs (filename_.c_str(),std::ios::app); //ofstream輸出用。ios::app以追加的方式打開文件，所有输出附加在文件末尾。.c_str()將string轉成char。

    static geometry_msgs::Pose previous_pose; //變數，前一個點 //只執行一次static
    static bool recevice_once = false; //定義為false

    //座標轉換形式xyz
    //current_pose_x = msg -> pose.pose.position.z; //引用z座標，存於current_pose_x
    //current_pose_y = msg -> pose.pose.position.x;
    //current_pose_z = msg -> pose.pose.position.y;



    if(!recevice_once) //bool為false 則符合條件
    {
        /*ofs << "x,y,z"<< std::endl;  //csv檔 第一列x y z
        ofs << std::fixed << std::setprecision(3) << current_pose.position.x <<","  //第一組數據無法（後-前）
        << current_pose.position.y << ","<<current_pose.position.z<< std::endl;  //std::fixed顯示小數點所有值，不是用科學記號。setprecision(3) 到小數點後三位。*/
        
        ofs << "x,y"<< std::endl;  
        ofs << std::fixed << std::setprecision(3) << current_pose.position.x <<","  
        << current_pose.position.y << std::endl;    //x y

        recevice_once = true;
        previous_pose = current_pose;
    }
    else
    {
        double distance = sqrt(pow((current_pose.position.x-previous_pose.position.x),2)+
                            pow((current_pose.position.y-previous_pose.position.y),2));  //[(x1 -x0)^2+(y1 -y0)^2]開根號 ＝距離
        if (distance > interval_) //距離大於1.0
        {
            /*ofs << std::fixed << std::setprecision(3) << current_pose.position.x <<","
            << current_pose.position.y << ","<<current_pose.position.z<< std::endl;*/
            ofs << std::fixed << std::setprecision(3) << current_pose.position.x <<","
            << current_pose.position.y << std::endl;  //x y
            previous_pose = current_pose;
            ROS_INFO("receive once"); //終端顯示
        }
    }
}


int main(int argc ,char **argv )
{
    ros::init (argc,argv,"waypoint_saver"); //初始化
    ROS_INFO("waypoint_saver_start"); //終端顯示
    WaypointSaver ws; //呼叫class WaypointSaver
    ros::spin();
    return 0;
}
