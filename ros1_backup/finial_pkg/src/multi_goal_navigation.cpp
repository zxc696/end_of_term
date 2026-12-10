#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <tf/transform_datatypes.h>
#include <sensor_msgs/LaserScan.h> // 新增: 雷達資料格式
#include <termios.h>
#include <stdio.h>
#include <unistd.h>
#include <map>
#include <vector>
#include <string>
#include <iostream>
#include <algorithm> // 新增: 用於 std::min

#include "std_msgs/Int32.h"
#include "std_msgs/String.h"

#include <atomic>
std::atomic<int> g_pending_room{-1};
std::atomic<int> g_pending_key{-1};

// define MoveBaseAction action client
typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

// 新增 WALL_FOLLOW 模式
enum class Mode { TELEOP, AUTO, WALL_FOLLOW };

static struct termios oldt, newt;


// ==========================================
// 避障/沿牆功能變數 (來自參考程式碼 2)
// ==========================================
double g_safety_distance = 0.5;   // 安全距離
double g_forward_speed = 0.2;     // 自動前進速度
double g_turn_speed = 0.5;        // 旋轉速度
double g_back_speed = -0.1;       // 後退速度
bool g_obstacle_detected = false; // 障礙物偵測旗標
int c;
// 雷達回調函式
void laserCallback(const sensor_msgs::LaserScan::ConstPtr& scan) {
    // 取得前方一定範圍內的最小距離 (參考程式碼邏輯)
    // 這裡加了邊界檢查以防雷達數據不足
    int range_count = scan->ranges.size();
    if (range_count == 0) return;

    // 取前方 10 筆數據 (開頭與結尾)
    double min_left = 100.0;
    double min_right = 100.0;

    if (range_count > 10) {
         min_left = *std::min_element(scan->ranges.begin(), scan->ranges.begin() + 10);
         min_right = *std::min_element(scan->ranges.end() - 10, scan->ranges.end());
    } else {
         // 若雷達點數過少，直接取全部最小值
         min_left = *std::min_element(scan->ranges.begin(), scan->ranges.end());
    }

    double front_distance = std::min(static_cast<double>(min_left), static_cast<double>(min_right));

    // 判斷是否小於安全距離
    if (front_distance < g_safety_distance) {
        g_obstacle_detected = true;
    }
}



// 輔助函式: 後退 (Blocking)
void moveBackward(ros::Publisher &pub) {
    geometry_msgs::Twist twist;
    ros::Rate rate(10); // 10 Hz
    twist.linear.x = g_back_speed;
    twist.angular.z = 0.0;

    ROS_WARN("Obstacle! Moving backward...");
    // 執行 1 秒 (10 * 0.1s)
    for (int i = 0; i < 10; ++i) {
        pub.publish(twist);
        rate.sleep();
    }
    // 停止
    twist.linear.x = 0.0;
    pub.publish(twist);
}

// 輔助函式: 旋轉 90 度 (Blocking)
void rotate90Degrees(ros::Publisher &pub) {
    geometry_msgs::Twist twist;
    ros::Rate rate(10); // 10 Hz
    twist.linear.x = 0.0;
    twist.angular.z = g_turn_speed;

    ROS_WARN("Rotating...");
    // 執行 2 秒 (20 * 0.1s)
    for (int i = 0; i < 20; ++i) {
        pub.publish(twist);
        rate.sleep();
    }
    // 停止
    twist.angular.z = 0.0;
    pub.publish(twist);
    
    g_obstacle_detected = false; // 重置旗標
}

// ==========================================
// 鍵盤與終端機設定
// ==========================================
void initTermios()
{
  tcgetattr(STDIN_FILENO, &oldt);
  newt = oldt;
  newt.c_lflag &= ~(ICANON | ECHO);
  tcsetattr(STDIN_FILENO, TCSANOW, &newt);
}

void resetTermios()
{
  tcsetattr(STDIN_FILENO, TCSANOW, &oldt);
}

int kbhit()
{
  struct timeval tv;
  fd_set rdfs;
  tv.tv_sec = 0;
  tv.tv_usec = 0;
  FD_ZERO(&rdfs);
  FD_SET(STDIN_FILENO, &rdfs);
  select(STDIN_FILENO+1, &rdfs, NULL, NULL, &tv);
  if (FD_ISSET(STDIN_FILENO, &rdfs)) {
    return getchar();
  }
  return -1;
}

int n;
char k;
int web_mod = 0;

void room_numCallback(const std_msgs::Int32::ConstPtr& msg){
    n = msg->data;
    if (n >= 1 && n <= 9) {
        g_pending_room.store(n);
        ROS_INFO("Received room num from web: %d", n);
    } else {
        ROS_WARN("Room num out of range: %d", n);
    }
}

void modeCallback(const std_msgs::String::ConstPtr& msg){
    if (msg->data.size() != 1) {
        ROS_WARN("[WEB] key_cmd invalid length: %zu", msg->data.size());
        return;
    }
    k = msg->data[0];
    if (k=='t' || k=='v' || k=='o' || k=='q') {
        g_pending_key.store((int)k);
        if(k == 't'){
            web_mod = 1;
        }
        ROS_INFO("[WEB] key_cmd = %c", k);
    } else {
        ROS_WARN("[WEB] key_cmd invalid: %c", k);
    }
}
    
// Navigation to Goal
bool navigateToGoal(MoveBaseClient &ac, double x, double y, double yaw) {
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map";
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = x;
    goal.target_pose.pose.position.y = y;
    goal.target_pose.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);

    ROS_INFO("Sending goal: x=%.2f, y=%.2f, yaw=%.2f", x, y, yaw);
    ac.sendGoal(goal);
    ac.waitForResult();

    if (ac.getState() == actionlib::SimpleClientGoalState::SUCCEEDED) {
        ROS_INFO("Goal reached successfully!");
        return true;
    } else {
        ROS_WARN("Failed to reach the goal.");
        return false;
    }
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "multi_goal_navigation_with_v_mode");
    ros::NodeHandle nh;

    // 訂閱雷達 (新增)
    ros::Subscriber laser_sub = nh.subscribe("/scan", 10, laserCallback);
    ros::Subscriber room_num_sub = nh.subscribe("/room_num", 10, room_numCallback);
    ros::Subscriber mode_sub = nh.subscribe("/mode", 10, modeCallback);
    
    // 發布速度
    ros::Publisher vel_pub = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
    
    // Setup Action Client
    MoveBaseClient ac("move_base", true);
    // 為了不讓程式一開始就卡住等待 move_base (若只想測試 'v' 功能)，可以用較短的 timeout 或非阻塞檢查
    // 但若必須用到導航功能，則需保留。
    ROS_INFO("Waiting for move_base action server...");
    ac.waitForServer(); 
    ROS_INFO("Connected to move_base server");

    // 定義房間
    std::map<std::string, std::vector<double>> rooms;
    rooms["1"] = {-6.0, -1.4, 0.0};
    rooms["2"] = {-6.0, 3.0, 0.0};
    rooms["3"] = {-2.4, 3.5, 0.0};
    rooms["4"] = {5.0, 2.5, 0.0};
    rooms["5"] = {1.5, 2.8, 0.0};
    rooms["6"] = {6.0, -2.5, 0.0};
    rooms["7"] = {2.5, -2.7, 0.0};
    rooms["8"] = {-2.0, -2.6, 0.0};
    rooms["9"] = {-2.4, 2.6, 0.0};

    Mode current_mode = Mode::TELEOP;

    double linear_vel  = 0.0;
    double angular_vel = 0.0;
    const double LIN_STEP = 0.1;
    const double ANG_STEP = 0.1;

    initTermios();
    
    ROS_INFO("Program Started.");
    ROS_INFO("  [TELEOP]: w/a/s/d to move, 'v' for Obstacle Avoid Mode, 'o' for Auto Nav.");
    ROS_INFO("  [AUTO]: Press 1-9 to navigate. 't' to switch to TELEOP.");
    ROS_INFO("  [WALL_FOLLOW]: Robot moves auto. Press 't' or 'x' to stop.");
    ROS_INFO("  Press 'q' to Quit.");

    ros::Rate loop_rate(20); // 20 Hz

    while (ros::ok())
    {
        // 1) 檢查有無按鍵
        c = kbhit();
        if(c != -1)
        {
            if(c == 'q') {
                ROS_INFO("Quit program.");
                break;
            }

            // ==========================================
            // 共用按鍵處理 (強制切回 TELEOP 或停止)
            // ==========================================
            if (c == 't') {
                ROS_INFO("Switching to TELEOP mode...");
                current_mode = Mode::TELEOP;
                linear_vel = 0.0;
                angular_vel = 0.0;
                // 發送一次停止命令
                geometry_msgs::Twist stop_twist;
                vel_pub.publish(stop_twist);
            }
            else if (c == 'x') {
                // 若在 WALL_FOLLOW 模式下按 x，也切回 TELEOP 並停止
                ROS_INFO("Stop command received. Switching to TELEOP.");
                current_mode = Mode::TELEOP;
                linear_vel = 0.0;
                angular_vel = 0.0;
            }
            else if (current_mode == Mode::TELEOP)
            {
                // ---- TELEOP 模式下的 key ----
                switch(c)
                {
                case 'w': linear_vel += LIN_STEP; break;
                case 's': linear_vel -= LIN_STEP; break;
                case 'a': angular_vel += ANG_STEP; break;
                case 'd': angular_vel -= ANG_STEP; break;
                
                // === 修改處: 'v' 按鍵功能 ===
                case 'v': 
                    ROS_INFO("Switching to WALL_FOLLOW / OBSTACLE AVOID mode...");
                    current_mode = Mode::WALL_FOLLOW;
                    g_obstacle_detected = false; // 重置狀態
                    break;
                // ==========================

                case 'o':
                    ROS_INFO("Switching to AUTO mode...");
                    current_mode = Mode::AUTO;
                    linear_vel = 0.0;
                    angular_vel = 0.0;
                    break;
                default: break;
                }
            }
            else if (current_mode == Mode::AUTO)
            {
                // ---- AUTO 模式下的 key (1~9) ----
                if (c >= '1' && c <= '9')
                {
                    std::string target_room = std::string(1, (char)c);
                    if(rooms.find(target_room) != rooms.end()) {
                        std::vector<std::string> navigation_sequence;
                        if (target_room == "3") {
                            ROS_INFO("Special Request: Visiting Room 9 before going to Room 3.");
                            navigation_sequence.push_back("9");
                            navigation_sequence.push_back("3");
                        } else {
                            navigation_sequence.push_back(target_room);
                        }

                        bool sequence_success = true;
                        for (const std::string& next_target : navigation_sequence)
                        {
                            double x = rooms[next_target][0];
                            double y = rooms[next_target][1];
                            double yaw = rooms[next_target][2];
                            
                            ROS_INFO("Navigating to Room [%s]...", next_target.c_str());
                            if (!navigateToGoal(ac, x, y, yaw)) {
                                ROS_WARN("Failed to reach Room [%s].", next_target.c_str());
                                sequence_success = false;
                                break; 
                            }
                            if (navigation_sequence.size() > 1) ros::Duration(1.0).sleep();
                        }
                        if(sequence_success) ROS_INFO("Navigation Sequence Completed.");
                    } else {
                        ROS_WARN("Room %s not defined.", target_room.c_str());
                    }
                }
                
            }
            // WALL_FOLLOW 模式下不處理額外按鍵 (除了 t, x, q 在上面已處理)
        }

        if(k == 'q') {
                ROS_INFO("Quit program.");
                break;
            }

            // ==========================================()
            // 共用按鍵處理 (強制切回 TELEOP 或停止)
            // ==========================================
            if ((k == 't') && web_mod == 1) {
                ROS_INFO("Switching to TELEOP mode...");
                current_mode = Mode::TELEOP;
                linear_vel = 0.0;
                angular_vel = 0.0;
                // 發送一次停止命令
                geometry_msgs::Twist stop_twist;
                vel_pub.publish(stop_twist);
                web_mod = 0;
            }
            else if (k == 'x') {
                // 若在 WALL_FOLLOW 模式下按 x，也切回 TELEOP 並停止
                ROS_INFO("Stop command received. Switching to TELEOP.");
                current_mode = Mode::TELEOP;
                linear_vel = 0.0;
                angular_vel = 0.0;
            }
            else if (current_mode == Mode::TELEOP )
            {
                // ---- TELEOP 模式下的 key ----
                switch(k)
                {
                // === 修改處: 'v' 按鍵功能 ===
                case 'v': 
                    ROS_INFO("Switching to WALL_FOLLOW / OBSTACLE AVOID mode...");
                    current_mode = Mode::WALL_FOLLOW;
                    g_obstacle_detected = false; // 重置狀態
                    break;
                // ==========================

                case 'o':
                    ROS_INFO("Switching to AUTO mode...");
                    current_mode = Mode::AUTO;
                    linear_vel = 0.0;
                    angular_vel = 0.0;
                    break;
                default: break;
                }
                web_mod = 0;
            }


        if (current_mode == Mode::AUTO){
            if (n >= 1 && n <= 9) {
                char c_web = static_cast<char>('0' + n);
                std::string target_room = std::string(1, (char)c_web);
                if(rooms.find(target_room) != rooms.end()) {
                    std::vector<std::string> navigation_sequence;
                    if (target_room == "3") {
                        ROS_INFO("Special Request: Visiting Room 9 before going to Room 3.");
                        navigation_sequence.push_back("9");
                        navigation_sequence.push_back("3");
                    } else {
                        navigation_sequence.push_back(target_room);
                    }

                    bool sequence_success = true;
                    for (const std::string& next_target : navigation_sequence)
                    {
                        double x = rooms[next_target][0];
                        double y = rooms[next_target][1];
                        double yaw = rooms[next_target][2];
                                
                        ROS_INFO("Navigating to Room [%s]...", next_target.c_str());
                        if (!navigateToGoal(ac, x, y, yaw)) {
                            ROS_WARN("Failed to reach Room [%s].", next_target.c_str());
                            sequence_success = false;
                            break; 
                        }
                        if (navigation_sequence.size() > 1) ros::Duration(1.0).sleep();
                    }
                    if(sequence_success) ROS_INFO("Navigation Sequence Completed.");
                } else {
                    ROS_WARN("Room %s not defined.", target_room.c_str());
                }
            }
        }
        
        // 2) 根據模式執行動作
        if(current_mode == Mode::TELEOP)
        {
            geometry_msgs::Twist twist;
            twist.linear.x = linear_vel;
            twist.angular.z = angular_vel;
            vel_pub.publish(twist);
        }
        else if(current_mode == Mode::WALL_FOLLOW)
        {
            // === 執行第二份程式碼的邏輯 ===
            if (g_obstacle_detected) {
                // 控制邏輯: 後退 -> 旋轉
                // 注意: 這些函式裡面有 sleep，會暫時阻塞迴圈
                moveBackward(vel_pub);
                rotate90Degrees(vel_pub);
            } else {
                // 無障礙物 -> 持續前進
                geometry_msgs::Twist twist;
                twist.linear.x = g_forward_speed;
                twist.angular.z = 0.0;
                vel_pub.publish(twist);
            }
        }
        else // Mode::AUTO
        {
            // AUTO 模式由 move_base 控制，此處不發送 cmd_vel
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

    resetTermios();
    return 0;
}