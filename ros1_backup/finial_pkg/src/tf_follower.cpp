#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <tf/transform_listener.h>
#include <algorithm>
#include <cmath>

// 全域變數
double g_safety_distance = 0.5;   // 避障觸發距離
double g_stop_distance = 0.1;     // 跟隨停止距離
double g_max_speed = 2.0;         // 最大跟隨速度
bool g_obstacle_detected = false;

// TF Frames
std::string g_my_frame;
std::string g_leader_frame;

// 雷達回調
void laserCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
    int range_count = scan->ranges.size();
    if (range_count == 0) return;

    // 取前方約 30 度範圍內的最小值 (假設 Index 0 為正前方)
    int range_idx = range_count / 12; 
    double min_dist = 100.0;
    
    // 檢查前方左側與右側讀數
    auto check_min = [&](int start, int end) {
        for(int i = start; i < end; ++i) {
            double d = scan->ranges[i];
            
            // 修改這裡：加入 "&& d > 0.05"
            // 意思是：數值必須大於 5 公分才算有效距離，過濾掉 0.0 的雜訊
            if(!std::isinf(d) && !std::isnan(d) && d > 0.05 && d < min_dist) {
                min_dist = d;
            }
        }
    };

    // ... 前面的 for 迴圈 ...

    // [新增這行] 印出它到底看到了多少距離？
    // ROS_INFO_THROTTLE(0.5, "[%s] Min Dist: %.3f", scan->header.frame_id.c_str(), min_dist);

    check_min(0, range_idx);
    check_min(range_count - range_idx, range_count);

    if (min_dist < g_safety_distance) {
        g_obstacle_detected = true;
    } else {
        g_obstacle_detected = false;
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "tf_follower_node");
    
    // "nh_private" 用來讀取參數 (~param)
    ros::NodeHandle nh_private("~"); 
    // "nh_public" 用來訂閱與發布 Topic (相對於 Namespace)
    ros::NodeHandle nh_public; 

    // 1. 讀取參數
    nh_private.param<std::string>("my_frame", g_my_frame, "base_footprint");
    nh_private.param<std::string>("leader_frame", g_leader_frame, "leader_base");
    nh_private.param<double>("max_speed", g_max_speed, 0.25);
    
    // 增加 Topic 名稱參數，增加靈活性
    std::string scan_topic, cmd_vel_topic;
    nh_private.param<std::string>("scan_topic", scan_topic, "scan");
    nh_private.param<std::string>("cmd_vel_topic", cmd_vel_topic, "cmd_vel");

    ROS_INFO("Follower Config: My[%s] -> Leader[%s] | MaxSpeed: %.2f", 
             g_my_frame.c_str(), g_leader_frame.c_str(), g_max_speed);

    // 2. 訂閱與發布 (使用 nh_public 確保在 Namespace 下正確運作)
    ros::Subscriber laser_sub = nh_public.subscribe(scan_topic, 10, laserCallback);
    ros::Publisher vel_pub = nh_public.advertise<geometry_msgs::Twist>(cmd_vel_topic, 10);

    tf::TransformListener listener;
    ros::Rate rate(20.0);

    while (ros::ok()) {
        geometry_msgs::Twist cmd;

        // --- 優先級 1: 避障 ---
        if (g_obstacle_detected) {
            // ROS_WARN_THROTTLE(1.0, "[%s] OBSTACLE MODE! Dist: %.2f", g_my_frame.c_str(), g_stop_distance);
            cmd.linear.x = 0.0;
            cmd.angular.z = 0.5; 
        } 
        // --- 優先級 2: 跟隨 ---
        else {
            tf::StampedTransform transform;
            try {
                // 查詢座標
                listener.waitForTransform(g_my_frame, g_leader_frame, ros::Time(0), ros::Duration(0.5));
                listener.lookupTransform(g_my_frame, g_leader_frame, ros::Time(0), transform);

                double x = transform.getOrigin().x(); 
                double y = transform.getOrigin().y(); 
                double distance = sqrt(x*x + y*y);
                double angle = atan2(y, x);

                // [關鍵 DEBUG] 印出所有變數
                // ROS_INFO_THROTTLE(1.0, "[%s] Status: FOLLOWING | Dist: %.3f (Stop: %.2f) | Angle: %.3f | MaxSpeed: %.2f", 
                                //   g_my_frame.c_str(), distance, g_stop_distance, angle, g_max_speed);

                if (distance > g_stop_distance) {
                    // P 控制
                    double speed = 0.5 * (distance - g_stop_distance);
                    
                    // 速度限制
                    if(speed > g_max_speed) speed = g_max_speed;
                    if(speed < 0) speed = 0; // 保護

                    cmd.linear.x = speed;
                    cmd.angular.z = 1.5 * angle;
                } else {
                    // 距離太近
                    // ROS_INFO_THROTTLE(1.0, "[%s] Status: STOPPED (Too close)", g_my_frame.c_str());
                    cmd.linear.x = 0.0;
                    cmd.angular.z = 0.0;
                }

            } catch (tf::TransformException &ex) {
                // TF 錯誤
                // ROS_WARN_THROTTLE(1.0, "[%s] TF ERROR: %s", g_my_frame.c_str(), ex.what());
                cmd.linear.x = 0.0;
                cmd.angular.z = 0.0;
            }
        }
        
        // [最終 DEBUG] 印出最終發布的速度
        if (cmd.linear.x == 0.0 && cmd.angular.z == 0.0) {
             // 只有全零的時候才印，避免洗版
            //  ROS_INFO_THROTTLE(2.0, "[%s] FINAL CMD is ZERO! Why?", g_my_frame.c_str());
        }

        vel_pub.publish(cmd);
        ros::spinOnce();
        rate.sleep();
    }
    return 0;
}