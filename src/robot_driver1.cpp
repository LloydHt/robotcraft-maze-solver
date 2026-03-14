#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Pose2D.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Range.h>
#include <std_msgs/Float32.h>
#include <tf/transform_broadcaster.h>
#include <tf/tf.h>  // pour createQuaternionFromYaw

class RobotDriver
{
private:
    ros::NodeHandle nh;

    ros::Subscriber pose_sub;
    ros::Subscriber front_dist_sub, right_dist_sub, left_dist_sub;

    ros::Publisher odom_pub;
    ros::Publisher ir_front_pub, ir_right_pub, ir_left_pub;

    tf::TransformBroadcaster tf_broadcaster;

public:
    RobotDriver()
    {
        // Subscriber sur /pose (geometry_msgs::Pose2D)
        pose_sub = nh.subscribe<geometry_msgs::Pose2D>("/pose", 10, &RobotDriver::poseCallback, this);

        // Subscribers sur les distances
        front_dist_sub = nh.subscribe<std_msgs::Float32>("/front_distance", 10, &RobotDriver::frontCallback, this);
        right_dist_sub = nh.subscribe<std_msgs::Float32>("/right_distance", 10, &RobotDriver::rightCallback, this);
        left_dist_sub  = nh.subscribe<std_msgs::Float32>("/left_distance", 10, &RobotDriver::leftCallback, this);

        // Publishers
        odom_pub = nh.advertise<nav_msgs::Odometry>("/odom", 10);
        ir_front_pub = nh.advertise<sensor_msgs::Range>("/base_scan_1", 10);
        ir_right_pub = nh.advertise<sensor_msgs::Range>("/base_scan_3", 10);
        ir_left_pub  = nh.advertise<sensor_msgs::Range>("/base_scan_2", 10);
    }

    void poseCallback(const geometry_msgs::Pose2D::ConstPtr& msg)
    {
        geometry_msgs::Pose pose_msg;
        pose_msg.position.x = msg->x;
        pose_msg.position.y = msg->y;
        pose_msg.position.z = 0.0;

        tf::Quaternion q = tf::createQuaternionFromYaw(msg->theta);
        pose_msg.orientation.x = q.x();
        pose_msg.orientation.y = q.y();
        pose_msg.orientation.z = q.z();
        pose_msg.orientation.w = q.w();

        nav_msgs::Odometry odom_msg;
        odom_msg.header.stamp = ros::Time::now();
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = "base_link"; // Add this line
        odom_msg.pose.pose = pose_msg;
        odom_pub.publish(odom_msg);

        tf::Transform transform;
        transform.setOrigin(tf::Vector3(pose_msg.position.x, pose_msg.position.y, pose_msg.position.z));
        transform.setRotation(q);
        tf_broadcaster.sendTransform(
            tf::StampedTransform(transform, ros::Time::now(), "odom", "base_link"));
    }

    void frontCallback(const std_msgs::Float32::ConstPtr& msg)
    {
        ir_front_pub.publish(makeRangeMsg(msg->data, "front_ir"));
    }

    void rightCallback(const std_msgs::Float32::ConstPtr& msg)
    {
        ir_right_pub.publish(makeRangeMsg(msg->data, "right_ir"));
    }

    void leftCallback(const std_msgs::Float32::ConstPtr& msg)
    {
        ir_left_pub.publish(makeRangeMsg(msg->data, "left_ir"));
    }

    sensor_msgs::Range makeRangeMsg(float range, const std::string& frame_id)
    {
        sensor_msgs::Range r;
        r.header.stamp = ros::Time::now();
        r.header.frame_id = frame_id;
        r.radiation_type = sensor_msgs::Range::INFRARED; // valeur 1
        r.field_of_view = 0.034906585;  // 2 degrés en radians
        r.min_range = 0.1;
        r.max_range = 0.8;
        r.range = range;
        return r;
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "robot_driver1");
    RobotDriver driver;
    ros::spin();
    return 0;
}
