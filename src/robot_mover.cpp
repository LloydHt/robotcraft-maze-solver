#include <ros/ros.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <actionlib_msgs/GoalStatusArray.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf/transform_datatypes.h>
#include <tf/tf.h>
#include <cmath>

geometry_msgs::Pose current_pose;
bool have_pose = false;
int move_base_status = -1;

void poseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
  current_pose = msg->pose.pose;
  have_pose = true;
}

void statusCallback(const actionlib_msgs::GoalStatusArray::ConstPtr& msg) {
  if (!msg->status_list.empty()) {
    move_base_status = msg->status_list.back().status;
  }
}

double getYaw(const geometry_msgs::Quaternion& quat) {
  tf::Quaternion q;
  tf::quaternionMsgToTF(quat, q);
  return tf::getYaw(q);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "maze_solver");
  ros::NodeHandle nh;

  ros::Publisher initial_pub = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>("/initialpose", 10);
  ros::Publisher goal_pub = nh.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);
  ros::Publisher cancel_pub = nh.advertise<actionlib_msgs::GoalID>("/move_base/cancel", 10);
  ros::Subscriber pose_sub = nh.subscribe("/amcl_pose", 10, poseCallback);
  ros::Subscriber status_sub = nh.subscribe("/move_base/status", 10, statusCallback);

  // Wait for ROS connections
  ros::Duration(2.0).sleep();

  // Define poses (x, y, yaw)
  struct SimplePose {
    double x, y, yaw;
  };

  SimplePose initial = {-0.224, 1.822, -0.093}; 
  SimplePose intermediate = {2.326, -1.807, -3.15};
  SimplePose final_pose = {0.623, -2.591, -1.597};

  // Publish initial pose
  geometry_msgs::PoseWithCovarianceStamped init_msg;
  init_msg.header.stamp = ros::Time::now();
  init_msg.header.frame_id = "map";
  init_msg.pose.pose.position.x = initial.x;
  init_msg.pose.pose.position.y = initial.y;
  init_msg.pose.pose.position.z = 0.0;
  init_msg.pose.pose.orientation = tf::createQuaternionMsgFromYaw(initial.yaw);

  // Set covariance
  for (int i = 0; i < 36; ++i) {
    init_msg.pose.covariance[i] = 0.0;
  }
  init_msg.pose.covariance[0] = 0.25;   // x
  init_msg.pose.covariance[7] = 0.25;   // y
  init_msg.pose.covariance[35] = 0.0685; // yaw

  initial_pub.publish(init_msg);
  ROS_INFO("Published initial pose: x=%f, y=%f, yaw=%f", initial.x, initial.y, initial.yaw);

  // Wait for AMCL to update
  ros::Duration(2.0).sleep();

  // Wait until we receive the first pose
  while (ros::ok() && !have_pose) {
    ros::spinOnce();
    ros::Duration(0.1).sleep();
  }

  // Goals to send
  std::vector<SimplePose> goals = {intermediate, final_pose};

  const double PI = 3.141592653589793;
  const double POS_TOL = 1.0;  // Increased position tolerance
  const double YAW_TOL = 0.8;  // Increased yaw tolerance
  const double TIMEOUT = 100.0; // Timeout in seconds

  for (const auto& g : goals) {
    // Cancel any previous goals
    actionlib_msgs::GoalID cancel_msg;
    cancel_msg.id = "";
    cancel_pub.publish(cancel_msg);
    ROS_INFO("Cancelled previous goals.");
    ros::Duration(0.5).sleep();

    // Publish new goal
    geometry_msgs::PoseStamped goal_msg;
    goal_msg.header.stamp = ros::Time::now();
    goal_msg.header.frame_id = "map";
    goal_msg.pose.position.x = g.x;
    goal_msg.pose.position.y = g.y;
    goal_msg.pose.position.z = 0.0;
    goal_msg.pose.orientation = tf::createQuaternionMsgFromYaw(g.yaw);

    goal_pub.publish(goal_msg);
    ROS_INFO("Published goal: x=%f, y=%f, yaw=%f", g.x, g.y, g.yaw);

    // Wait until goal is reached or timeout
    bool reached = false;
    ros::Time start_time = ros::Time::now();
    move_base_status = -1;

    while (ros::ok() && !reached && (ros::Time::now() - start_time) < ros::Duration(TIMEOUT)) {
      ros::spinOnce();

      if (move_base_status == 3) { // SUCCEEDED
        double dx = current_pose.position.x - goal_msg.pose.position.x;
        double dy = current_pose.position.y - goal_msg.pose.position.y;
        double dist = std::sqrt(dx * dx + dy * dy);

        double yaw_current = getYaw(current_pose.orientation);
        double yaw_goal = getYaw(goal_msg.pose.orientation);
        double dyaw = std::fabs(yaw_current - yaw_goal);
        if (dyaw > PI) dyaw = 2 * PI - dyaw;

        if (dist < POS_TOL && dyaw < YAW_TOL) {
          reached = true;
          ROS_INFO("Goal reached: x=%f, y=%f, yaw=%f", g.x, g.y, g.yaw);
        }
      } else if (move_base_status == 4 || move_base_status == 5) { // ABORTED or REJECTED
        ROS_WARN("Goal failed with status %d. Moving to next goal.", move_base_status);
        break;
      }

      ros::Duration(0.1).sleep();
    }

    if (!reached) {
      ROS_WARN("Timeout or failure while trying to reach goal: x=%f, y=%f, yaw=%f", g.x, g.y, g.yaw);
    }

    // Wait before sending the next goal
    ros::Duration(0.5).sleep();
  }

  ROS_INFO("Maze navigation sequence completed.");
  return 0;
}