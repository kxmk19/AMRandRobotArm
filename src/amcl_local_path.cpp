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



constexpr double pi() { return M_PI; }              // pi = 3.14159265358979323846...
double deg2rad(double x) { return x * pi() / 180; } //角度轉徑度
double rad2deg(double x) { return x * 180 / pi(); } //徑度轉角度
class MPCWaypointGenerator
{
    public:
    MPCWaypointGenerator() // class initialization
    {     
        //Subscriber//
        org_waypoint_sub = nh_.subscribe("/array_topic",1000,&MPCWaypointGenerator::callbackorgwp,this);              //from global_path.cpp
        change_path_sub = nh_.subscribe("/change_path", 1000, &MPCWaypointGenerator::change_path_callback, this);     //from change.cpp
        //ndt_pose_sub = nh_.subscribe("/ndt_pose",1000,&MPCWaypointGenerator::current_pose_callback,this);
        //hdl_pose_sub = nh_.subscribe("/odom",1000,&MPCWaypointGenerator::current_pose_callback,this);
        hdl_pose_sub = nh_.subscribe("/amcl_pose",1000,&MPCWaypointGenerator::current_pose_callback,this);
        //sub_current_WP_num_ = nh_.subscribe("current_waypoint_num",1000, &MPCWaypointGenerator::callbackcurrentwp,this);
        
        //Pubisher//
        to_mpc_following_wp = nh_.advertise<std_msgs::Float64MultiArray>("/mpc_waypoints",1000);
        pub_stop_end = nh_.advertise<std_msgs::Bool>("/stop_end",1000);
        //pub_on_curve = nh_.advertise<std_msgs::Bool>("on_curve",1000);

        //rviz//
        final_wp_show = nh_.advertise<visualization_msgs::MarkerArray>("/final_wp",1);

    };

    void run(){
        /*while(ros::ok()){
            //std::cout<<"mpc_waypoint_generator_running_start"<<std::endl;
        }*/
    }
 
    private:
    ros::NodeHandle nh_;

    //publisher//
    ros::Publisher wp_extend_to_rviz;
    ros::Publisher final_wp_show;
    ros::Publisher to_mpc_following_wp;
    ros::Publisher pub_on_curve;
    ros::Publisher pub_stop_end;

    //subscriber// 
    ros::Subscriber org_waypoint_sub;
    ros::Subscriber change_path_sub;
    //ros::Subscriber ndt_pose_sub;
    ros::Subscriber hdl_pose_sub;
    ros::Subscriber sub_current_WP_num_;
    ////////////



    //data type//
    geometry_msgs::Pose current_org_waypoint;
    geometry_msgs::Pose next_org_waypoint;

    std::vector<double> org_waypoint_vector_x;
    std::vector<double> org_waypoint_vector_y;

    std::vector<double> current_org_waypoint_vector_x;
    std::vector<double> current_org_waypoint_vector_y;
    
    std::vector<double> current_org_waypoint_vector_x_1;
    std::vector<double> current_org_waypoint_vector_y_1;

    std::vector<double> new_waypoint_vector_x;
    std::vector<double> new_waypoint_vector_y;

    std::vector<double> org_wp_rearange_waypoint_x;
    std::vector<double> org_wp_rearange_waypoint_y;

    std::vector<double> org_wp_rearange_waypoint_x_1;
    std::vector<double> org_wp_rearange_waypoint_y_1;

    std::vector<double> final_pub_wp_x;
    std::vector<double> final_pub_wp_y;

    std::vector<double> final_pub_wp_x_1;
    std::vector<double> final_pub_wp_y_1;


    std::vector<double> fullpath_pub_to_localpath;
    std_msgs::Float64MultiArray full_path_msg;
    std_msgs::Bool stop_msg;


    std::vector<double> distance_calc_vector;
    std::vector<double> start_id_vector;
    //std::vector<float> next_org_waypoint_vector_x;
    //std::vector<float> next_org_waypoint_vector_y;

    geometry_msgs::Pose2D base_link_point;
    float current_yaw = 0; 
    //float lane_width = 1.5;
    //float vertical_wp_angle;


    //int back_waypoint_num_ = 5;   // original 2
    //int front_waypoint_num_ = 5;  // original 5 // twice 8 //
    //int add_middle_point_num = 1;

    bool change_path_bool = false;
    bool stop = false;
    double distance_calc ;
    int start_id =-1 ;
 
  
 
//---------------callback function---------------//
 
// original global path
    void callbackorgwp(const std_msgs::Float64MultiArrayConstPtr &msg){     //original waypoint
        ROS_INFO("get_from_waypoint_loader_data");

        org_waypoint_vector_x.clear();
        org_waypoint_vector_y.clear();
        for(size_t i = 0 ; i < msg->data.size() ; i += 2){
        org_waypoint_vector_x.push_back(msg->data[i]);
        org_waypoint_vector_y.push_back(msg->data[i+1]);        
        }

        //std::cout<<"org_waypoint_vector_x.size() = "<<org_waypoint_vector_x.size()<<std::endl;
        //std::cout<<"org_waypoint_vector_y.size() = "<<org_waypoint_vector_y.size()<<std::endl;
    }


// change global path
    void change_path_callback(const std_msgs::Float64MultiArrayConstPtr &msg)
    {
        std::cout << "Get New waypoints " << std::endl;
        new_waypoint_vector_x.clear();
        new_waypoint_vector_y.clear();
        for(size_t i = 0; i < msg->data.size(); i+=2)
        {
            new_waypoint_vector_x.push_back(msg->data[i]);
            new_waypoint_vector_y.push_back(msg->data[i+1]);
        }

        change_path_bool = true;

    }

// current pose
    void current_pose_callback(const geometry_msgs::PoseWithCovarianceStampedConstPtr &msg)
    {      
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
            current_yaw = M_PI + M_PI+current_yaw;                        // current yaw = current + 2*pi
        }
        base_link_point.theta = yaw;                                        // Temporarily store the yaw angle into theta in the structure base_link_point

        //Use original or change of global path
        current_org_waypoint_vector_x.clear();
        current_org_waypoint_vector_y.clear();
        if(change_path_bool == false){ //使用原始全域路徑
            std::cout << "Use org_waypoint_vector !" << std::endl;
            current_org_waypoint_vector_x = org_waypoint_vector_x;
            current_org_waypoint_vector_y = org_waypoint_vector_y;
        }
        else if(change_path_bool == true){ //使用換道全域路徑
            std::cout << "Use new_waypoint_vector !" << std::endl;
            current_org_waypoint_vector_x = new_waypoint_vector_x;
            current_org_waypoint_vector_y = new_waypoint_vector_y;
        }
        std::cout<<"current_org_waypoint_vector_x.size() = "<<current_org_waypoint_vector_x.size()<<std::endl;
        std::cout<<"current_org_waypoint_vector_y.size() = "<<current_org_waypoint_vector_y.size()<<std::endl;


        //distance_calc_vector.clear();                                     // clear the vector variable "distance_calc_vector" (initailization)
        double nearest_distance = 999;                                       // declare the double variable "nearest_distance" is 100


        for(size_t i = 0;i<current_org_waypoint_vector_x.size();i++)
        {
            distance_calc = sqrt(pow(current_org_waypoint_vector_x[i]-base_link_point.x,2)+
                                 pow(current_org_waypoint_vector_y[i]-base_link_point.y,2));
            
            //std::cout<<"distance_calc = "<<distance_calc_vector.size()<<std::endl;

            //distance_calc_vector.push_back(distance_calc);

            //std::cout<<"distance_calc = "<<distance_calc<<std::endl;

            if(distance_calc < nearest_distance){
                    nearest_distance = distance_calc;

                    //std::cout<<"nearest_distance = "<<nearest_distance<<std::endl;
                    start_id  = i;
                    //std::cout<<"~~~~~~~~~~first_start_id = "<<start_id<<std::endl;
                } 
        }  

        if(nearest_distance >5)   //如果最短距離大於5 重設start_id
        {
            start_id = -1; 
        }

        org_wp_rearange_waypoint_x.clear();
        org_wp_rearange_waypoint_y.clear();


        if(start_id < 0 || start_id > current_org_waypoint_vector_x.size())   //ex: size()=101, 但路徑點只到100 
        {

            start_id = current_org_waypoint_vector_x.size()-2;
            std::cout<<"second_start_id = "<<start_id<<std::endl;

        }

        ROS_INFO("starting_waypoint_for mpc is: %d", start_id);

        
        //int front_waypoint_num_ = 8; //前8
        int front_waypoint_num_ = 12; //前10
        //int front_waypoint_num_ = 14; //前14
        // int front_waypoint_num_ = 20; //前12
        //int front_waypoint_num_ = 12; //前12

        //int front_waypoint_num_ = 12; //0507 會很晃
        //int front_waypoint_num_ = 10;
        //int front_waypoint_num_ = 6;

        if(front_waypoint_num_ + start_id > current_org_waypoint_vector_x.size()) // 9+93=102>101
        {
            double front = 0;

            front = (start_id+front_waypoint_num_)-current_org_waypoint_vector_x.size(); //102-101=1
            
            if(front < 0)
            {
                front = front *-1;
            }
            

            std::cout<<"front_waypoint_num_  = "<< front <<std::endl;

           for(int i = start_id; i<current_org_waypoint_vector_x.size()  ;  i+=1) 
            {
                //ROS_INFO("add interpolated extra points2");
                org_wp_rearange_waypoint_x.push_back(current_org_waypoint_vector_x.at(i));   //93~100, 8個點
                org_wp_rearange_waypoint_y.push_back(current_org_waypoint_vector_y.at(i));
            }

            //20240321
            ROS_INFO("org_wp_rearange_waypoint_x.size()");
            std::cout << "size() = " << org_wp_rearange_waypoint_x.size() << std::endl;
            if(org_wp_rearange_waypoint_x.size() <= 4)
            {
                stop = true;
                stop_msg.data = stop;
                pub_stop_end.publish(stop_msg);
                ROS_WARN("front_waypoint_num_ + start_id > current_org_waypoint_vector_x.size() !!!!!!!!!!");
            }
            

        }
        else                                                                    //92+9=101
        {
            for(int i = 0; i<front_waypoint_num_;  i+=1)
            {
                //ROS_INFO("add interpolated extra points2");
                org_wp_rearange_waypoint_x.push_back(current_org_waypoint_vector_x.at(start_id+i));  //ex:start_id=5, 5~13, 9個點
                org_wp_rearange_waypoint_y.push_back(current_org_waypoint_vector_y.at(start_id+i));  //ex:start_id=92, 92~100, 9個點
            }

        }
        

 
      
        


        //int back_waypoint_num_ = 0;   //後0個
        int back_waypoint_num_ = 2;   //後2個


        std::cout<<"back_waypoint_num_  = "<< back_waypoint_num_ <<std::endl;

        
        if( back_waypoint_num_ > start_id )
        {
            ROS_INFO("back_waypoint_num_ Large");
            
            double back = 0;
            
            back = (start_id - back_waypoint_num_)*-1;

            if(back > start_id)
            {
                back = start_id;
                std::cout<<"NEW_ back = "<< back <<std::endl;
                for(int i = 0; i< back; i+=1)
                {
                    org_wp_rearange_waypoint_x.push_back(current_org_waypoint_vector_x.at(i));
                    org_wp_rearange_waypoint_y.push_back(current_org_waypoint_vector_y.at(i));
                }
            }

            if(back <= start_id)
            {
                back = start_id;
                std::cout<<"NEW_ back 1 = "<< back <<std::endl;
                for(int i = 0; i< start_id; i+=1)
                {
                    org_wp_rearange_waypoint_x.push_back(current_org_waypoint_vector_x.at(i));
                    org_wp_rearange_waypoint_y.push_back(current_org_waypoint_vector_y.at(i));
                }
            }
            
        }else
        {
            ROS_INFO("back_waypoint_num_ NOT Large");

            for(int i = 0;i<back_waypoint_num_; i+=1)
            {
            
            org_wp_rearange_waypoint_x.push_back(current_org_waypoint_vector_x.at(start_id-i));
            org_wp_rearange_waypoint_y.push_back(current_org_waypoint_vector_y.at(start_id-i) );
            }
        }


            
            //if(final_pub_wp.size()<21){
            
            //std::cout<<"org_wp_rearange_waypoint_x.size =  "<<org_wp_rearange_waypoint_x.size()<<std::endl;
            final_pub_wp_x = org_wp_rearange_waypoint_x;
            final_pub_wp_y = org_wp_rearange_waypoint_y;

            //final_pub_wp_x_1 = org_wp_rearange_waypoint_x_1;
            //final_pub_wp_y_1 = org_wp_rearange_waypoint_y_1;

            //std::cout<<"final_pub_wp.size =  "<<final_pub_wp.size()<<std::endl;
            
            visualization_msgs::MarkerArray open_plan_plot_msg;
            visualization_msgs::Marker lane_waypoint_marker;
            lane_waypoint_marker.header.frame_id = "map";
            lane_waypoint_marker.ns = "global_lane_array_marker";
            lane_waypoint_marker.type = visualization_msgs::Marker::POINTS;
            lane_waypoint_marker.action = visualization_msgs::Marker::ADD;
            lane_waypoint_marker.scale.x = 0.25;
            lane_waypoint_marker.scale.y = 0.25; 
            

            open_plan_plot_msg.markers.clear();
            
            geometry_msgs::Point point;
            fullpath_pub_to_localpath.clear(); 

 
            /*visualization_msgs::MarkerArray open_plan_plot_msg_1;
            visualization_msgs::Marker lane_waypoint_marker_1;
            lane_waypoint_marker_1.header.frame_id = "map";
            lane_waypoint_marker_1.ns = "global_lane_array_marker";
            lane_waypoint_marker_1.type = visualization_msgs::Marker::POINTS;
            lane_waypoint_marker_1.action = visualization_msgs::Marker::ADD;
            lane_waypoint_marker_1.scale.x = 0.2;
            lane_waypoint_marker_1.scale.y = 0.2; 

            open_plan_plot_msg_1.markers.clear();
            geometry_msgs::Point point1;*/
           

            std::cout<<"final_pub_wp_x size() = "<< final_pub_wp_x.size() <<std::endl;
            for(size_t i = 0;i<final_pub_wp_x.size();i++){

                point.x = final_pub_wp_x[i];
                point.y = final_pub_wp_y[i];

                lane_waypoint_marker.points.push_back(point);
                lane_waypoint_marker.color.a = 0.9;
                lane_waypoint_marker.color.r = 0.0;
                lane_waypoint_marker.color.g = 1.0;
                lane_waypoint_marker.color.b = 0.0;
                fullpath_pub_to_localpath.push_back(point.x);
                fullpath_pub_to_localpath.push_back(point.y);

            }

                open_plan_plot_msg.markers.push_back(lane_waypoint_marker);     
                final_wp_show.publish(open_plan_plot_msg);         
                full_path_msg.data = fullpath_pub_to_localpath;
                to_mpc_following_wp.publish(full_path_msg);

                //sleep(0.5);
                
 
                
                //ros::Duration gan(0.1);
                //gan.sleep();

            /*for(size_t i = 0;i<final_pub_wp_x_1.size();i++){

                point1.x = final_pub_wp_x_1[i];
                point1.y = final_pub_wp_y_1[i];

                lane_waypoint_marker_1.points.push_back(point1);
                lane_waypoint_marker_1.color.a = 0.9;
                lane_waypoint_marker_1.color.r = 0.0;
                lane_waypoint_marker_1.color.g = 1.0;
                lane_waypoint_marker_1.color.b = 0.0;

            }
                open_plan_plot_msg_1.markers.push_back(lane_waypoint_marker_1);     
                final_wp_show_1.publish(open_plan_plot_msg_1); */
 




             //final_pub_wp_x.clear();

    }

};


/*--------------------main function--------------------*/
int main(int argc, char **argv)
{
    ros::init(argc, argv,"amcl_local_path");
    ROS_INFO("~~~~~local path start~~~~");
    MPCWaypointGenerator obj;
    obj.run();
    //sleep(5);
    ros::spin();
    return 0;

}