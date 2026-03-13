#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Int32.h>
#include <sensor_msgs/Imu.h>
#include <tf/transform_broadcaster.h>

double pose_x  = 0.0;
double pose_y  = 0.0;
double a = 0.0;
double b = 0.0;
double c = 0.0;
double d = 0.0;

void Imu_Callback(const sensor_msgs::Imu &msg)
{
   double a1 = tf::getYaw(msg.orientation);
   printf("a1 is %.2f",a1);
   double a2 = a1;//-3*M_PI/6;
   geometry_msgs::Quaternion odom_th = tf::createQuaternionMsgFromYaw(a2);
   a = odom_th.w;
   b = odom_th.x;
   c = odom_th.y;
   d = odom_th.z;
}

void Odom_Callback(const nav_msgs::Odometry &msg)
{ 
   pose_x = msg.pose.pose.position.x;
   pose_y = msg.pose.pose.position.y;
}

int main(int argc,char** argv)
{
   ros::init(argc,argv,"imu_merge");
   ros::NodeHandle ndHandle("");

   ros::Subscriber sub_imu = ndHandle.subscribe("imu_data", 1, Imu_Callback);
   ros::Subscriber sub_milege = ndHandle.subscribe("odom", 1, Odom_Callback);
   ros::Publisher odom_imu_pub = ndHandle.advertise<nav_msgs::Odometry>("odom_combined", 1);
   tf::TransformBroadcaster odom_broadcaster_;
   while(ros::ok())
   {
      nav_msgs::Odometry odom_tf;
      odom_tf.header.stamp = ros::Time::now();
      odom_tf.header.frame_id = "odom_combined";
      odom_tf.header.frame_id = "base_footprint";
      odom_tf.pose.pose.position.x = pose_x;
      odom_tf.pose.pose.position.y = pose_y;
      odom_tf.pose.pose.position.z = 0.0;
      //geometry_msgs::Quaternion odom_th = tf::createQuaternionMsgFromYaw(th);
      odom_tf.pose.pose.orientation.w = a;
      odom_tf.pose.pose.orientation.x = b;
      odom_tf.pose.pose.orientation.y = c;
      odom_tf.pose.pose.orientation.z = d;
      odom_imu_pub.publish(odom_tf);
      
     geometry_msgs::TransformStamped odom_trans;     /* first, we'll publish the transform over tf */
    odom_trans.header.stamp = ros::Time::now();
    odom_trans.header.frame_id = "odom_combined";
    odom_trans.child_frame_id  = "base_footprint";
    odom_trans.transform.translation.x = pose_x;
    odom_trans.transform.translation.y = pose_y;
    odom_trans.transform.translation.z = 0.0;
    odom_trans.transform.rotation = odom_tf.pose.pose.orientation;
    odom_broadcaster_.sendTransform(odom_trans);    /* send the transform */
      ros::spinOnce();
   }
   return 0;
}
