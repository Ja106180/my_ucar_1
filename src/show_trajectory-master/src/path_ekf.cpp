#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>

nav_msgs::Path path1;
nav_msgs::Path path2;
ros::Publisher path_pub1;
ros::Publisher path_pub2;
void draw_path1_callback(const nav_msgs::Odometry::ConstPtr &msg)
{
	path1.header.stamp = ros::Time::now();
	path1.header.frame_id = "/map";
        ros::Time current_time = ros::Time::now();

	geometry_msgs::PoseStamped this_pose_stamped;
	this_pose_stamped.pose.position.x = msg->pose.pose.position.x;
	this_pose_stamped.pose.position.y = msg->pose.pose.position.y;

	this_pose_stamped.pose.orientation.x = msg->pose.pose.orientation.x;;
	this_pose_stamped.pose.orientation.y = msg->pose.pose.orientation.y;;
	this_pose_stamped.pose.orientation.z = msg->pose.pose.orientation.z;
	this_pose_stamped.pose.orientation.w = msg->pose.pose.orientation.w;

	this_pose_stamped.header.stamp = current_time;
	this_pose_stamped.header.frame_id = "/map";

	path1.poses.push_back(this_pose_stamped);
	path_pub1.publish(path1);
}

void draw_path2_callback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg)
{
	path2.header.stamp = ros::Time::now();
	path2.header.frame_id = "/map";
        ros::Time current_time = ros::Time::now();

	geometry_msgs::PoseStamped this_pose_stamped;
	this_pose_stamped.pose.position.x = msg->pose.pose.position.x;
	this_pose_stamped.pose.position.y = msg->pose.pose.position.y;

	this_pose_stamped.pose.orientation.x = msg->pose.pose.orientation.x;;
	this_pose_stamped.pose.orientation.y = msg->pose.pose.orientation.y;;
	this_pose_stamped.pose.orientation.z = msg->pose.pose.orientation.z;
	this_pose_stamped.pose.orientation.w = msg->pose.pose.orientation.w;

	this_pose_stamped.header.stamp = current_time;
	this_pose_stamped.header.frame_id = "/map";

	path2.poses.push_back(this_pose_stamped);
	path_pub2.publish(path2);
}

main(int argc, char **argv)
{
	ros::init(argc, argv, "draw_path");

	ros::NodeHandle n;
	path_pub1 = n.advertise<nav_msgs::Path>("odom_trajectory", 1, true);
        path_pub2 = n.advertise<nav_msgs::Path>("odom_imu_trajectory", 1, true);

	ros::Subscriber sub1 = n.subscribe("/odom", 10, draw_path1_callback);
        ros::Subscriber sub2 = n.subscribe("/odom_combined", 10, draw_path2_callback);
	ros::Rate loop_rate(1);
	ros::spin();
	return 0;
}
