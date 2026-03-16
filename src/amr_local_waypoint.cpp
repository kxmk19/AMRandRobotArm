#include <ros/ros.h>
#include <math.h>
#include <tf/tf.h>
#include <iostream>
#include <algorithm>
#include <std_msgs/Bool.h>
#include <std_msgs/Int32.h>
#include <std_msgs/UInt64.h>
#include <std_msgs/Float64MultiArray.h>
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/Pose2D.h"
#include <geometry_msgs/PoseStamped.h>
#include "geometry_msgs/PoseWithCovarianceStamped.h"
#include "vector"
#include "nav_msgs/Odometry.h"
#include "visualization_msgs/MarkerArray.h"
#include "nav_msgs/Path.h"



constexpr double pi() { return M_PI; }              // pi = 3.14159265358979323846...
double deg2rad(double x) { return x * pi() / 180; } //角度轉徑度
double rad2deg(double x) { return x * 180 / pi(); } //徑度轉角度

class MPCWaypointGenerator
{
    public:
    MPCWaypointGenerator() // class initialization
    {     
        //Subscriber//
        amcl_pose_sub = nh_.subscribe("/amcl_pose",1000,&MPCWaypointGenerator::current_pose_callback,this);  // amcl定位資訊
        astar_path_sub = nh_.subscribe("/nav_path",100,&MPCWaypointGenerator::astar_callback,this);          // astar全域路徑
        csv_waypoint_sub = nh_.subscribe("/array_topic",1000,&MPCWaypointGenerator::callbackorgwp,this);     // from global_path.cpp 路徑來自csv檔

        //Pubisher//
        to_mpc_following_wp = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_waypoints",1000);  // 發布給控制器 pid/mpc...
        pub_stop_end = nh_.advertise<std_msgs::Bool>("/stop_end",1000);                           // 發布，讓載具停下

        //rviz//
        astar_local_show = nh_.advertise<visualization_msgs::MarkerArray>("/astar_local",1);

    };

    void run(){
        // 在ROS系統正常運行 (ros::ok() 返回 true) 的情況下，程式會不斷重複執行循環內的內容。
        /*while(ros::ok()){
            //std::cout<<"mpc_waypoint_generator_running_start"<<std::endl;
        }*/
    }
 
    private:
    // ROS中管理通信的對象。它負責創建ROS節點、訂閱和發布話題、服務和客戶端的呼叫等。
    ros::NodeHandle nh_;

    //publisher//
    ros::Publisher to_mpc_following_wp;
    ros::Publisher pub_stop_end;
    ros::Publisher astar_local_show;

    //subscriber// 
    ros::Subscriber amcl_pose_sub;
    ros::Subscriber astar_path_sub;
    ros::Subscriber csv_waypoint_sub;
    ////////////


    //data type//
    std::vector<double> csv_waypoint_vector_x;          // csv路徑
    std::vector<double> csv_waypoint_vector_y;

    std::vector<double> astar_waypoint_vector_x;        // astar路徑
    std::vector<double> astar_waypoint_vector_y;

    std::vector<double> current_waypoint_vector_x;      // 當前使用的全域路徑
    std::vector<double> current_waypoint_vector_y;

    std::vector<double> local_waypoint_x;               //  local waypoints，預進行曲線擬合的一段路徑
    std::vector<double> local_waypoint_y;

    std::vector<double> final_pub_wp_x;                 // [x1, x2, ..., x99 , x100]
    std::vector<double> final_pub_wp_y;                 // [y1, y2, ..., y99 , y100]
    std::vector<double> fullpath_pub_to_localpath;      // 最終發布出去的路徑   [x1, y1, x2, y2, ..., x99, y99, x100, y100]

    std_msgs::Float64MultiArray full_path_msg;          // 發布給控制器的訊息格式
    std_msgs::Bool stop_msg;                            // 發布給載具，"停下"的訊息格式
    geometry_msgs::Pose2D base_link_point;              // 儲存當下座標x,y
    float current_yaw = 0;                              // 儲存當下車頭角度 

    bool stop = false;                                  // 預設"停下"指令＝0，表示載具不用停止不動 ; 若為1(true)，則表示載具須停止不移動
    double distance_calc ;
    int start_id = -1 ;                                 // 最近路徑點的id

    nav_msgs::Path path;
    double pose_x = 0;
    double pose_y = 0;
    double pose_z = 0;
    bool astar_path_bool = true;                       // 預設"是否使用astar規劃的路徑"＝false，表示使用的是csv路徑 ; 若為true，表示使用astar的路徑
 
  
 
//---------------callback function---------------//
 
// csv global path 使用csv檔
    void callbackorgwp(const std_msgs::Float64MultiArrayConstPtr &msg)   
    {
        ROS_INFO("get_from_waypoint_loader_data");
        csv_waypoint_vector_x.clear();
        csv_waypoint_vector_y.clear();
        for(size_t i = 0 ; i < msg->data.size() ; i += 2)
        {
            csv_waypoint_vector_x.push_back(msg->data[i]);
            csv_waypoint_vector_y.push_back(msg->data[i+1]);        
        }
        //astar_path_bool = false;

        //std::cout<<"csv_waypoint_vector_x.size() = "<<csv_waypoint_vector_x.size()<<std::endl;
        //std::cout<<"csv_waypoint_vector_y.size() = "<<csv_waypoint_vector_y.size()<<std::endl;
    }

// astar global path 使用astar規劃的路徑
    void astar_callback(const nav_msgs::PathConstPtr &msg)  
    {
        std::cout << "Get astar waypoints " << std::endl;
        astar_waypoint_vector_x.clear();
        astar_waypoint_vector_y.clear();
        for (size_t i = 0; i < msg->poses.size(); ++i)
        {
            geometry_msgs::PoseStamped pose = msg->poses[i];    // 獲取當前的PoseStamped
            // path.poses.push_back(pose);                      // 累加到path.poses中

            // 座標轉換形式xyz
            // pose_x = pose.pose.position.x; 
            // pose_y = pose.pose.position.y;
            // pose_z = pose.pose.position.z;

            astar_waypoint_vector_x.push_back(pose.pose.position.x);
            astar_waypoint_vector_y.push_back(pose.pose.position.y);
        }
        //std::cout<<"astar_waypoint_vector_x.size() = "<<astar_waypoint_vector_x.size()<<std::endl;
        //std::cout<<"astar_waypoint_vector_y.size() = "<<astar_waypoint_vector_y.size()<<std::endl;

        // 表示使用astar規劃的路徑
        astar_path_bool = true;

    }

// current pose 當前位置，來自amcl
    void current_pose_callback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &msg)
    {      
        // 當下座標x,y
        base_link_point.x = msg->pose.pose.position.x;                      // vehicle coordinate x 
        base_link_point.y = msg->pose.pose.position.y;                      // vehicle coordinate y
        
        tf::Quaternion q(msg->pose.pose.orientation.x,                      //用 tf::Quaternion(四元數)宣告一個q,將msg(current pose)中提取的四元數傳給q
                         msg->pose.pose.orientation.y,
                         msg->pose.pose.orientation.z,
                         msg->pose.pose.orientation.w);
        tf::Matrix3x3 m(q);                                                 // 將四元數轉換成 3*3 旋轉矩陣形式
        double roll;                                                        // Declare roll angle(Rotate around the x-axis)
        double pitch;                                                       // Declare pitch angle(Rotate around the y-axis)
        double yaw;                                                         // Declare yaw angle(Rotate around the z-axis)
        m.getRPY(roll,pitch,yaw);                                           // Extract roll, pitch, yaw from m
        current_yaw = yaw;                                                  // Temporarily store the calculated yaw into current yaw
        if(current_yaw < 0)
        {                                                                  // If the yaw angle is less than zero
            current_yaw = M_PI + M_PI + current_yaw;                        // current yaw = current + 2*pi
        }
        base_link_point.theta = yaw;                                        // Temporarily store the yaw angle into theta in the structure base_link_point

        // Use csv or astar of global path
        current_waypoint_vector_x.clear();
        current_waypoint_vector_y.clear();
        if(astar_path_bool == false)
        {
            std::cout << "Use csv_waypoint_vector !" << std::endl;
            current_waypoint_vector_x = csv_waypoint_vector_x;
            current_waypoint_vector_y = csv_waypoint_vector_y;
        }
        else if(astar_path_bool == true)
        {
            std::cout << "Use astar_waypoint_vector !" << std::endl;
            if(astar_waypoint_vector_x.size() < 1)
            {
                current_waypoint_vector_x.push_back(0);
                current_waypoint_vector_y.push_back(0);
                std::cout << "~~ Wait astar path ~~~" << std::endl;
            }
            else{
                current_waypoint_vector_x = astar_waypoint_vector_x;
                current_waypoint_vector_y = astar_waypoint_vector_y;
            }
        }
        std::cout<<"current_waypoint_vector_x.size() = "<<current_waypoint_vector_x.size()<<std::endl;
        std::cout<<"current_waypoint_vector_y.size() = "<<current_waypoint_vector_y.size()<<std::endl;

        // 計算與當下座標最近的路徑點
        double nearest_distance = 999;                                       // declare the double variable "nearest_distance" is 999
        for(size_t i = 0 ; i < current_waypoint_vector_x.size() ; i++)
        {
            // 計算當下座標與各個路徑點的距離
            distance_calc = sqrt(pow(current_waypoint_vector_x[i]-base_link_point.x,2)+
                                 pow(current_waypoint_vector_y[i]-base_link_point.y,2));
            //std::cout<<"distance_calc = "<<distance_calc<<std::endl;

            if(distance_calc < nearest_distance)
            {
                nearest_distance = distance_calc;
                //std::cout<<"nearest_distance = "<<nearest_distance<<std::endl;

                // 最近路徑點的id
                start_id  = i;
                //std::cout<<"~~~~~~~~~~first_start_id = "<<start_id<<std::endl;
            } 
        }  

        // 如果最短距離大於5 重設start_id
        if(nearest_distance > 5)   
        {
            start_id = -1; 
        }

        local_waypoint_x.clear();
        local_waypoint_y.clear();
        if(start_id < 0 || start_id > current_waypoint_vector_x.size())   //ex: size()=101，vector:[0]~[100]
        {
            start_id = current_waypoint_vector_x.size()-2;                //ex: 102-2=100
            std::cout<<"second_start_id = "<<start_id<<std::endl;
        }
        ROS_INFO("starting_waypoint_for mpc is: %d", start_id);

// 取前?個點  
        int front_wp_num = 10;

        if(start_id + front_wp_num > current_waypoint_vector_x.size()) //ex: 若start_id＝92 ， 92+10=102>101 ， 前10個點為[93]~[102]
        {
            double front = 0;
            front = (start_id + front_wp_num) - current_waypoint_vector_x.size(); //102-101=1
            
            if(front < 0)
            {
                front = front *-1;
            }

            std::cout<<"front_wp_num  = "<< front <<std::endl;

           for(int i = start_id ; i < current_waypoint_vector_x.size() ; i+=1)  //ex: 取[92]~[100]，9個點
            {
                //ROS_INFO("add interpolated extra points2");
                local_waypoint_x.push_back(current_waypoint_vector_x.at(i));   
                local_waypoint_y.push_back(current_waypoint_vector_y.at(i));
            }

            ROS_INFO("local_waypoint_x.size()");
            std::cout << "size() = " << local_waypoint_x.size() << std::endl;
            if(local_waypoint_x.size() <= 4)
            {
                stop = true;
                stop_msg.data = stop;
                pub_stop_end.publish(stop_msg);
                ROS_WARN("front_wp_num + start_id > current_org_waypoint_vector_x.size() !!!!!!!!!!");
            }
        
        }
        else   //ex: 若start_id＝91 ， 91+10 <= 101
        {
            for(int i = 0 ; i < front_wp_num ;  i+=1)
            {
                //ROS_INFO("add interpolated extra points2");
                local_waypoint_x.push_back(current_waypoint_vector_x.at(start_id+i));  //ex:start_id=5, [5]~[14], 10個點
                local_waypoint_y.push_back(current_waypoint_vector_y.at(start_id+i));  //ex:start_id=91, [91]~[100], 10個點
            }

        }
        
// 取後?個點  
        int back_wp_num = 4;   //後4個
        std::cout<<"back_wp_num  = "<< back_wp_num <<std::endl;

        if( back_wp_num > start_id )  //ex: start_id=3 ， 如果向後取4個點，[-1]~[2]
        {
            ROS_INFO("back_wp_num Large");
            double back = 0;
            back = (start_id - back_wp_num)*-1;   //ex: id=1, [-3]~[0] -> 1-4=-3 ， -3*-1＝3 ， 3>1
                                                  //ex: id=2, [-2]~[1] -> 2-4=-2 ， -2*-1＝2 ， 2＝2
                                                  //ex: id=3, [-1]~[2] -> 3-4=-1 ， -1*-1＝1 ， 1<3

            if(back > start_id)
            {
                back = start_id;                                                            //ex: start_id=1
                std::cout<<"NEW_ back = "<< back <<std::endl;
                for(int i = 0; i< back; i+=1)
                {
                    local_waypoint_x.push_back(current_waypoint_vector_x.at(i)); //ex: [0] (向後只剩下一個點)
                    local_waypoint_y.push_back(current_waypoint_vector_y.at(i));
                }
            }

            if(back <= start_id)
            {
                back = start_id;                                                            //ex: start_id=2
                std::cout<<"NEW_ back 1 = "<< back <<std::endl;
                for(int i = 0; i< start_id; i+=1)
                {
                    local_waypoint_x.push_back(current_waypoint_vector_x.at(i)); //ex: [0][1] (向後有2個點)
                    local_waypoint_y.push_back(current_waypoint_vector_y.at(i));
                }
            }
            
        }else  //ex: start_id=50 ， 如果向後取4個點，[46]~[49]
        {
            ROS_INFO("back_wp_num NOT Large");
            for(int i = 0 ; i < back_wp_num ; i+=1)   
            {
                local_waypoint_x.push_back(current_waypoint_vector_x.at(start_id-i));  //ex: [50]~[47]
                local_waypoint_y.push_back(current_waypoint_vector_y.at(start_id-i));
            }
        }
        //std::cout<<"local_waypoint_x.size =  "<<local_waypoint_x.size()<<std::endl;


//rviz & publish
        final_pub_wp_x = local_waypoint_x;
        final_pub_wp_y = local_waypoint_y;
        std::cout<<"final_pub_wp_x.size =  "<<final_pub_wp_x.size()<<std::endl;
        
        visualization_msgs::MarkerArray show_local_wp_msg;
        visualization_msgs::Marker show_waypoint_marker;
        show_waypoint_marker.header.frame_id = "map";
        show_waypoint_marker.ns = "show_local_wp_marker";
        show_waypoint_marker.type = visualization_msgs::Marker::POINTS;
        show_waypoint_marker.action = visualization_msgs::Marker::ADD;
        show_waypoint_marker.scale.x = 0.25;  // 可視化時每個點的大小
        show_waypoint_marker.scale.y = 0.25; 

        show_local_wp_msg.markers.clear();
        fullpath_pub_to_localpath.clear(); 
        for(size_t i = 0 ; i < final_pub_wp_x.size() ; i++)  
        {
            geometry_msgs::Point point;   // 取局部路徑的每個點
            point.x = final_pub_wp_x[i];
            point.y = final_pub_wp_y[i];

            show_waypoint_marker.points.push_back(point);  // 可視化時每個點的座標值
            show_waypoint_marker.color.a = 0.9;            // 可視化時每個點的透明度
            show_waypoint_marker.color.r = 0.6;            // 可視化時每個點的顏色
            show_waypoint_marker.color.g = 0.1;
            show_waypoint_marker.color.b = 0.0;
            fullpath_pub_to_localpath.push_back(point.x);  // 每個點累加至新vector
            fullpath_pub_to_localpath.push_back(point.y);
        }

// 最終發布
        show_local_wp_msg.markers.push_back(show_waypoint_marker);     
        astar_local_show.publish(show_local_wp_msg);         
        full_path_msg.data = fullpath_pub_to_localpath;
        to_mpc_following_wp.publish(full_path_msg);
    }

};


/*--------------------main function--------------------*/
int main(int argc, char **argv)
{
    ros::init(argc, argv,"amr_local_waypoint");           // 初始化節點node = "amr_local_waypoint"
    ROS_INFO("~~~~~amr_local_waypoint code start~~~~");   // 終端顯示
    MPCWaypointGenerator obj;                             // 創建一個MPCWaypointGenerator類型的對象，名稱為obj
    obj.run();                                            // 調用obj對象的run方法來執行此程式
    //sleep(5);                                           // 暫停5秒
    ros::spin();                                          // ROS的函數，進入事件處理循環，等待並處理來自ROS的消息
    return 0;

}