#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <fstream>
#include <vector>
#include <sstream>

struct PointData {
    double x, y;
};

class CsvPointPublisher {
public:
    CsvPointPublisher(ros::NodeHandle& nh, const std::string& csv_file, double publish_rate)
        : nh_(nh), current_index_(0), loop_rate_(publish_rate) {
        pub_ = nh_.advertise<geometry_msgs::PointStamped>("/csv_points", 10);
        if (!loadCSV(csv_file)) {
            ROS_ERROR("無法讀取 CSV 檔案: %s", csv_file.c_str());
            ros::shutdown();
        }
    }

    void run() {
        while (ros::ok() && current_index_ < points_.size()) {
            geometry_msgs::PointStamped msg;
            msg.header.stamp = ros::Time::now();
            msg.header.frame_id = "map";  // 設定座標系統
            msg.point.x = points_[current_index_].x;
            msg.point.y = points_[current_index_].y;
            msg.point.z = 0.0;  // 預設 z 為 0

            pub_.publish(msg);
            ROS_INFO_THROTTLE(1.0, "發布點: x=%.2f, y=%.2f", msg.point.x, msg.point.y);

            current_index_++;
            loop_rate_.sleep();
            ros::spinOnce();
        }
    }

private:
    ros::NodeHandle nh_;
    ros::Publisher pub_;
    std::vector<PointData> points_;
    size_t current_index_;
    ros::Rate loop_rate_;

    bool loadCSV(const std::string& file_path) {
        std::ifstream file(file_path);
        if (!file.is_open()) {
            return false;
        }

        std::string line;
        std::getline(file, line);  // 跳過標題行

        while (std::getline(file, line)) {
            std::stringstream ss(line);
            PointData point;
            char comma;
            if (ss >> point.x >> comma >> point.y) {
                points_.push_back(point);
            }
        }
        file.close();
        return !points_.empty();
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "csv_point_publisher");
    ros::NodeHandle nh;

    std::string csv_file = "/home/alpaca/nav/src/csv_data/report0224.csv";  // 設定 CSV 檔案路徑
    double publish_rate = 10.0;  // **100Hz 發布點**

    CsvPointPublisher publisher(nh, csv_file, publish_rate);
    publisher.run();

    return 0;
}
