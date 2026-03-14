#include "ros/ros.h"
#include "sensor_msgs/LaserScan.h"
#include "geometry_msgs/Twist.h"
#include <mutex>
#include <vector>
#include <algorithm>

#define STATE_LOST 0
#define STATE_FOLLOW_WALL 1
#define STATE_TURN_TO_WALL 2
#define STATE_AVOID_OBSTACLE 3

bool sensR = false, sensL = false, sensF = false; // Right, Left, Front sensors
double linear_speed = 0.5; // Reduced to 0.1 m/s
double angular_speed = 0.3;
double front_threshold_distance = 1.4; 
double critical_front_distance = 0.2; 
double wall_threshold_min = 0.4; 
double wall_threshold_max = 0.6; 
double left_sensor_range = 0.0; 
double filtered_left_range = 0.0; 
double front_sensor_range = 0.0;
std::vector<double> front_range_buffer; 
const size_t BUFFER_SIZE = 5; 
ros::Publisher cmd_vel_pub;
std::mutex sensor_mutex;
ros::Time last_wall_time; 
const double TIMEOUT = 5.0; 

// Move and turn simultaneously
void move_and_turn(double linear, double angular) {
    geometry_msgs::Twist cmd_msg;
    cmd_msg.linear.x = linear;
    cmd_msg.angular.z = 0.5* angular; // Positive for left, negative for right
    cmd_vel_pub.publish(cmd_msg);
}


void sensR_Callback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sensor_mutex);
    if (!msg->ranges.empty() && msg->ranges[0] >= msg->range_min && msg->ranges[0] <= msg->range_max && msg->ranges[0] < wall_threshold_max) {
        sensR = true;
    } else {
        sensR = false;
    }
    ROS_DEBUG("Right sensor range: %f, sensR: %d", msg->ranges[0], sensR);
}

void sensL_Callback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sensor_mutex);
    if (!msg->ranges.empty() && msg->ranges[0] >= msg->range_min && msg->ranges[0] <= msg->range_max) {
        sensL = msg->ranges[0] < wall_threshold_max + 0.2; // Relaxed detection
        left_sensor_range = msg->ranges[0];
        filtered_left_range = 0.7 * filtered_left_range + 0.3 * left_sensor_range; // Moving average
    } else {
        sensL = false;
        left_sensor_range = msg->range_max;
        filtered_left_range = msg->range_max;
    }
    ROS_DEBUG("Left sensor range: %f, filtered: %f, sensL: %d", left_sensor_range, filtered_left_range, sensL);
}

void sensF_Callback(const sensor_msgs::LaserScan::ConstPtr& msg) {
    std::lock_guard<std::mutex> lock(sensor_mutex);
    if (!msg->ranges.empty() && msg->ranges[0] >= msg->range_min && msg->ranges[0] <= msg->range_max) {
        front_sensor_range = msg->ranges[0];
        front_range_buffer.push_back(front_sensor_range);
        if (front_range_buffer.size() > BUFFER_SIZE) {
            front_range_buffer.erase(front_range_buffer.begin());
        }
        // Compute median
        std::vector<double> sorted_buffer = front_range_buffer;
        std::sort(sorted_buffer.begin(), sorted_buffer.end());
        double filtered_front_range = sorted_buffer[sorted_buffer.size() / 2];
        sensF = filtered_front_range < front_threshold_distance;
    } else {
        sensF = false;
        front_sensor_range = msg->range_max;
        front_range_buffer.push_back(front_sensor_range);
        if (front_range_buffer.size() > BUFFER_SIZE) {
            front_range_buffer.erase(front_range_buffer.begin());
        }
    }
    ROS_DEBUG("Front sensor range: %f, sensF: %d", front_sensor_range, sensF);
}

// State: No wall detected, move forward or search for wall
int lost() {
    std::lock_guard<std::mutex> lock(sensor_mutex);
    if (front_sensor_range < critical_front_distance) {
        move_and_turn(0.0, 0.0); // Stop to prevent collision
        ROS_INFO("Critical front distance: %f, stopping", front_sensor_range);
        return STATE_AVOID_OBSTACLE;
    }
    if (sensF) {
        ROS_INFO("Front obstacle detected: %f, switching to avoid", front_sensor_range);
        return STATE_AVOID_OBSTACLE;
    }
    if (sensL && filtered_left_range <= wall_threshold_max + 0.2) {
        last_wall_time = ros::Time::now();
        ROS_INFO("Left wall detected: %f, switching to follow", filtered_left_range);
        return STATE_FOLLOW_WALL;
    }
    move_and_turn(linear_speed, 0.0); // Move forward
    return STATE_LOST;
}

// State: Follow left wall with proportional control
int follow_wall() {
    std::lock_guard<std::mutex> lock(sensor_mutex);
    if (front_sensor_range < critical_front_distance) {
        move_and_turn(0.0, 0.0); // Stop to prevent collision
        ROS_INFO("Critical front distance: %f, stopping", front_sensor_range);
        return STATE_AVOID_OBSTACLE;
    }
    if (sensF) {
        ROS_INFO("Front obstacle detected: %f, switching to avoid", front_sensor_range);
        return STATE_AVOID_OBSTACLE;
    }
    if (!sensL || filtered_left_range > wall_threshold_max + 0.2) {
        ROS_INFO("Lost left wall: %f, switching to turn", filtered_left_range);
        return STATE_TURN_TO_WALL;
    }
    // Proportional control
    double desired_distance = (wall_threshold_min + wall_threshold_max) / 2.0;
    double error = filtered_left_range - desired_distance;
    double k_p = 2.0; // Adjusted for smoother control
    double angular = k_p * error; // Positive error -> turn left, negative -> turn right
    angular = std::max(-angular_speed, std::min(angular_speed, angular));
    move_and_turn(linear_speed, angular);
    last_wall_time = ros::Time::now();
    ROS_DEBUG("Following wall, distance: %f, angular: %f", filtered_left_range, angular);
    return STATE_FOLLOW_WALL;
}

// State: Turn left to find the wall
int turn_to_wall() {
    std::lock_guard<std::mutex> lock(sensor_mutex);
    if (front_sensor_range < critical_front_distance) {
        move_and_turn(0.0, 0.0); // Stop to prevent collision
        ROS_INFO("Critical front distance: %f, stopping", front_sensor_range);
        return STATE_AVOID_OBSTACLE;
    }
    if (sensF) {
        ROS_INFO("Front obstacle detected: %f, switching to avoid", front_sensor_range);
        return STATE_AVOID_OBSTACLE;
    }
    if (sensL && filtered_left_range <= wall_threshold_max + 0.2) {
        last_wall_time = ros::Time::now();
        ROS_INFO("Left wall detected: %f, switching to follow", filtered_left_range);
        return STATE_FOLLOW_WALL;
    }
    if ((ros::Time::now() - last_wall_time).toSec() > TIMEOUT) {
        ROS_INFO("Timeout, no wall found, resetting to lost");
        return STATE_LOST;
    }
    move_and_turn(0.0, angular_speed); // Turn left
    return STATE_TURN_TO_WALL;
}

// State: Avoid frontal obstacle by turning right
int avoid_obstacle() {
    std::lock_guard<std::mutex> lock(sensor_mutex);
    if (front_sensor_range < critical_front_distance) {
        move_and_turn(0.0, 0.0); // Stop to prevent collision
        ROS_INFO("Critical front distance: %f, stopping", front_sensor_range);
        return STATE_AVOID_OBSTACLE;
    }
    if (!sensF) {
        ROS_INFO("No front obstacle, checking left wall: %f", filtered_left_range);
        return sensL && filtered_left_range <= wall_threshold_max + 0.2
                   ? STATE_FOLLOW_WALL
                   : STATE_TURN_TO_WALL;
    }
    move_and_turn(0.0, -angular_speed); // Turn right
    ROS_DEBUG("Avoiding obstacle, front distance: %f", front_sensor_range);
    return STATE_AVOID_OBSTACLE;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "basic_maze_solver");
    ros::NodeHandle n;
    ros::Rate loop_rate(10); // 30 Hz

    // Load parameters
    n.param<double>("linear_speed", linear_speed, 0.1);
    n.param<double>("angular_speed", angular_speed, 0.5);
    n.param<double>("front_threshold_distance", front_threshold_distance, 0.4);
    n.param<double>("critical_front_distance", critical_front_distance, 0.08);
    n.param<double>("wall_threshold_min", wall_threshold_min, 0.3);
    n.param<double>("wall_threshold_max", wall_threshold_max, 0.7);

    // Validate parameters
    if (wall_threshold_min >= wall_threshold_max || front_threshold_distance <= critical_front_distance || linear_speed <= 0 || angular_speed <= 0) {
        ROS_ERROR("Invalid parameters");
        return 1;
    }

    cmd_vel_pub = n.advertise<geometry_msgs::Twist>("cmd_vel", 100);
    ros::Subscriber sensR_sub = n.subscribe("/base_scan_3", 100, sensR_Callback); // Right
    ros::Subscriber sensL_sub = n.subscribe("/base_scan_2", 100, sensL_Callback); // Left
    ros::Subscriber sensF_sub = n.subscribe("/base_scan_1", 100, sensF_Callback); // Front

    int state = STATE_LOST; // Start in LOST state
    last_wall_time = ros::Time::now();

    while (ros::ok()) {
        switch (state) {
            case STATE_LOST:
                ROS_INFO("Lost");
                state = lost();
                break;
            case STATE_FOLLOW_WALL:
                ROS_INFO("Follow Wall");
                state = follow_wall();
                break;
            case STATE_TURN_TO_WALL:
                ROS_INFO("Turn to Wall");
                state = turn_to_wall();
                break;
            case STATE_AVOID_OBSTACLE:
                ROS_INFO("Avoid Obstacle");
                state = avoid_obstacle();
                break;
            default:
                ROS_ERROR("Invalid State");
                state = STATE_LOST;
                break;
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

    // Stop the robot
    geometry_msgs::Twist stop_msg;
    cmd_vel_pub.publish(stop_msg);

    return 0;
}