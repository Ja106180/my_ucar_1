#include "ros/ros.h"
#include <tf/transform_broadcaster.h>
#include <opencv2/core/core.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <stdio.h>
#include <iostream>
#include <string>
#include <Eigen/Eigen>
#include <opencv2/core/eigen.hpp>
#include <std_srvs/Trigger.h>
#include <geometry_msgs/Twist.h>
#include <math.h>
#include <nav_msgs/Odometry.h>

using namespace cv;
using namespace std;

double fx = 412.433229;
double cx = 318.310004;
double fy = 414.182775;
double cy = 236.769192;
double k1 = -0.320394;
double k2 =  0.108028;
double p1 = -0.000993;
double p2 =  0.001297;
double k3 =  0;

int id_to_find = 0;

double marer_size = 100.0;//5.3; // 4.25; // cm
double d_x = 0.40;// m
double d_y = 0.0;// m
double d_yaw = 0.0;// m
double xy_goal_tolerance  = 0.03;
double yaw_goal_tolerance = 0.03;

double min_vel_       =  0.03;
double angle_min_vel_ =  0.15;
double max_vel_       =  0.6;
double accel_         =  0.2;
double angle_max_vel_ =  1.5;
double angle_accel_   =  1.5;
double tri_s = 0.5 * max_vel_ * max_vel_ / accel_;

nav_msgs::Odometry current_odom_;

bool first_odom_arrived_ = false; 

void odomCallback(const nav_msgs::Odometry& msg){
	if (!first_odom_arrived_)
	{
		first_odom_arrived_ = true;
		ROS_INFO("odomCallback: receive odom_msg.");
	}
	current_odom_ = msg;
}

bool ez_cmd_move(Eigen::Vector3d position,Eigen::Vector3d euler_angle){
	std::cout << "position: " << position << std::endl;
	std::cout << "euler_angle: " << euler_angle/3.14159*180 << std::endl;
	ros::NodeHandle nh;
	// tf::TransformBroadcaster markers_broadcaster_;
	ros::Publisher vel_pub_ = nh.advertise<geometry_msgs::Twist>("cmd_vel",10);
	ros::Rate   r(20);//20HZ
	bool move_finish = false;
	double delta_t = 0.05; // 50ms
	geometry_msgs::Twist vel_tmp;
	vel_tmp.linear.x = 0.0;
	vel_tmp.linear.y = 0.0;
	vel_tmp.angular.z = 0.0;
	double lx   = abs(position[0]);
	double ly   = abs(position[1]);
	double ld   = sqrt(lx*lx + ly*ly);
	double lyaw = abs(euler_angle[2]);
	std::cout << "lx: " << lx << std::endl;
	std::cout << "ly: " << ly << std::endl;
	std::cout << "ld: " << ld << std::endl;
	std::cout << "lyaw: " << lyaw << std::endl;
	position[0] > 0 ? vel_tmp.linear.x = lx/ld * 0.2 : vel_tmp.linear.x = lx/ld * -0.2;
	position[1] > 0 ? vel_tmp.linear.y = ly/ld * 0.2 : vel_tmp.linear.y = ly/ld * -0.2;
	while (ros::ok()&&!move_finish)
	{   
		ros::Duration tt;
		tt = ros::Time::now() - current_odom_.header.stamp;
		if (tt.toSec() > 0.05)
		{
			ROS_WARN("approach_server_zbar: odom msg is %f ago.",tt.toSec());
		}
		
		// ld -=  sqrt(vel_tmp.linear.x*vel_tmp.linear.x + vel_tmp.linear.y*vel_tmp.linear.y)*delta_t;
		ld -=  sqrt(current_odom_.twist.twist.linear.x*current_odom_.twist.twist.linear.x + current_odom_.twist.twist.linear.y*current_odom_.twist.twist.linear.y)*delta_t;
		// vel_tmp.linear.x = lx/ld * 0.3;
		// vel_tmp.linear.y = ly/ld * 0.3;
		vel_pub_.publish(vel_tmp);
		if (ld<=-0.01){//&& lyaw<=0
			move_finish = true;
			geometry_msgs::Twist vel_stop;
			vel_stop.linear.x  = 0.0;
			vel_stop.linear.y  = 0.0;
			vel_stop.angular.z = 0.0;
			vel_pub_.publish(vel_stop);
			r.sleep();
			break;
		}
		r.sleep();
	}
	std::cout << "before rotate lyaw: " << lyaw << std::endl;
	bool rotate_finish = false;
	vel_tmp.linear.x = 0.0;
	vel_tmp.linear.y = 0.0;
	vel_tmp.angular.z = 0.0;
	r.sleep();
	while (ros::ok()&&!rotate_finish){
		// vel_yaw 更新 
		lyaw -= abs(current_odom_.twist.twist.angular.z) * delta_t;
		euler_angle[2] > 0 ? vel_tmp.angular.z =  0.5 : vel_tmp.angular.z = -0.5;
		// vel_tmp.angular.z =  0.5;
		vel_pub_.publish(vel_tmp);
		if ( lyaw<=0 ){//&& lyaw<=0
			move_finish = true;
			geometry_msgs::Twist vel_stop;
			vel_stop.linear.x  = 0.0;
			vel_stop.linear.y  = 0.0;
			vel_stop.angular.z = 0.0;
			vel_pub_.publish(vel_stop);
			r.sleep();
			break;
		}
		r.sleep();
	}
	return true;
}


bool cmd_move(Eigen::Vector3d position,Eigen::Vector3d euler_angle){
	std::cout << "position: " << position << std::endl;
	std::cout << "euler_angle: " << euler_angle/3.14159*180 << std::endl;
	ros::NodeHandle nh;
	// tf::TransformBroadcaster markers_broadcaster_;
	ros::Publisher vel_pub_ = nh.advertise<geometry_msgs::Twist>("cmd_vel",10);
	ros::Rate   r(20);//20HZ
	bool move_finish = false;
	double delta_t = 0.05; // 50ms
	geometry_msgs::Twist vel_tmp;
	vel_tmp.linear.x = 0.0;
	vel_tmp.linear.y = 0.0;
	vel_tmp.angular.z = 0.0;
	double lx   = abs(position[0]);
	double ly   = abs(position[1]);
	double lyaw = abs(euler_angle[2]);
	std::cout << "lx: " << lx << std::endl;
	std::cout << "ly: " << ly << std::endl;
	std::cout << "lyaw: " << lyaw << std::endl;
	while (ros::ok()&&!move_finish)
	{   // vel_x 更新
		lx -= abs(vel_tmp.linear.x) * delta_t;
		if (0.5 * vel_tmp.linear.x * vel_tmp.linear.x / accel_ > lx){
			if (position[0] < 0){// 负
				if(vel_tmp.linear.x + delta_t * accel_ > 0){
					vel_tmp.linear.x = 0;
				}
				else{					
					vel_tmp.linear.x += delta_t * accel_;
				}				
			}
			else{              // 正
				if(vel_tmp.linear.x + delta_t * accel_ < 0){
					vel_tmp.linear.x = 0;
				}
				else{
					vel_tmp.linear.x -= delta_t * accel_;
				}
			}
		}
		else if (abs(vel_tmp.linear.x) < max_vel_){
			if (position[0] < 0){
				if (abs(vel_tmp.linear.x) < min_vel_)
				{
					vel_tmp.linear.x = -min_vel_;
				}
				else
				{
					vel_tmp.linear.x -= delta_t * accel_;
				}
			}
			else{
				if (abs(vel_tmp.linear.x) < min_vel_)
				{
					vel_tmp.linear.x = min_vel_;
				}
				else
				{
					vel_tmp.linear.x += delta_t * accel_;
				}
				// vel_tmp.linear.x += delta_t * accel_;
			}
		}
		else{
			if (position[0] < 0){
				vel_tmp.linear.x = max_vel_;
			}
			else{
				vel_tmp.linear.x = -max_vel_;
			}
			
		}
		
		// vel_y 更新
		ly -= abs(vel_tmp.linear.y) * delta_t;
		if (0.5 * vel_tmp.linear.y * vel_tmp.linear.y / accel_ > ly){
			if (position[1] < 0){
				if(vel_tmp.linear.y + delta_t * accel_ > 0){
					vel_tmp.linear.y = 0;
				}
				else{
					vel_tmp.linear.y += delta_t * accel_;
				}
			}
			else{
				if(vel_tmp.linear.y + delta_t * accel_ < 0){
					vel_tmp.linear.y = 0;
				}
				else{
					vel_tmp.linear.y -= delta_t * accel_;
				}
			}
		}
		else if (abs(vel_tmp.linear.y) < max_vel_){
			if (position[1] < 0){
				if (abs(vel_tmp.linear.y) < min_vel_)
				{
					vel_tmp.linear.y = -min_vel_;
				}
				else
				{
					vel_tmp.linear.y += delta_t * accel_;
				}
				// vel_tmp.linear.y -= delta_t * accel_;
			}
			else{
				if (abs(vel_tmp.linear.y) < min_vel_)
				{
					vel_tmp.linear.y = min_vel_;
				}
				else
				{
					vel_tmp.linear.y += delta_t * accel_;
				}
				// vel_tmp.linear.y += delta_t * accel_;
			}
		}
		else{
			if (position[1] < 0){
				vel_tmp.linear.y = max_vel_;
			}
			else{
				vel_tmp.linear.y = -max_vel_;
			}
		}
		
		vel_pub_.publish(vel_tmp);
		if ( lx<=0 && ly<=0 ){//&& lyaw<=0
			move_finish = true;
			geometry_msgs::Twist vel_stop;
			vel_stop.linear.x  = 0.0;
			vel_stop.linear.y  = 0.0;
			vel_stop.angular.z = 0.0;
			vel_pub_.publish(vel_stop);
			r.sleep();
			break;
		}
		r.sleep();
	}
	std::cout << "before rotate lyaw: " << lyaw << std::endl;
	bool rotate_finish = false;
	vel_tmp.linear.x = 0.0;
	vel_tmp.linear.y = 0.0;
	vel_tmp.angular.z = 0.0;
	r.sleep();
	while (ros::ok()&&!rotate_finish){
		// vel_yaw 更新 
		lyaw -= abs(vel_tmp.angular.z) * delta_t;
		if (0.5 * vel_tmp.angular.z * vel_tmp.angular.z / angle_accel_ > lyaw)
		{
			if (euler_angle[2] < 0){
				if(vel_tmp.angular.z + delta_t * angle_accel_ > 0){
					vel_tmp.angular.z = 0;
				}
				else{
					vel_tmp.angular.z += delta_t * angle_accel_;
				}
			}
			else{
				if(vel_tmp.angular.z + delta_t * angle_accel_ < 0){
					vel_tmp.angular.z = 0;
				}
				else{
					vel_tmp.angular.z -= delta_t * angle_accel_;
				}
			}
		}
		else if (abs(vel_tmp.angular.z) < angle_max_vel_){
			if (euler_angle[2] < 0){
				if (abs(vel_tmp.angular.z) < angle_min_vel_)
				{
					vel_tmp.angular.z = -angle_min_vel_;
				}
				else
				{
					vel_tmp.angular.z -= delta_t * angle_accel_;
				}
				// vel_tmp.angular.z -= delta_t * angle_accel_;
			}
			else{
				if (abs(vel_tmp.angular.z) < angle_min_vel_)
				{
					vel_tmp.angular.z = angle_min_vel_;
				}
				else
				{
					vel_tmp.angular.z += delta_t * angle_accel_;
				}
				// vel_tmp.angular.z += delta_t * angle_accel_;
			}
		}
		else{
			if (euler_angle[2] < 0){
				vel_tmp.angular.z = angle_max_vel_;
			}
			else{
				vel_tmp.angular.z = -angle_max_vel_;
			}
		}
		vel_pub_.publish(vel_tmp);
		std::cout << "rotate ： vel_pub_ lyaw = " << lyaw << std::endl;
		if ( lyaw <= 0 ){//&& 
			rotate_finish = true;
			geometry_msgs::Twist vel_stop;
			vel_stop.linear.x  = 0.0;
			vel_stop.linear.y  = 0.0;
			vel_stop.angular.z = 0.0;
			vel_pub_.publish(vel_stop);
			break;
		}
		r.sleep();
	}
	return true;
}
bool getGoalPose(Eigen::Vector3d & T_goal_in_base, Eigen::Vector3d & Angle_goal_in_base){
	Mat cameraMatrix = (cv::Mat_<float>(3, 3) <<
		fx, 0.0, cx,
		0.0, fy, cy,
		0.0, 0.0, 1.0);
	Mat distCoeffs = (cv::Mat_<float>(5, 1) << k1, k2, p1, p2, k3);
	cv::VideoCapture inputVideo;
	//todo
	inputVideo.open("/dev/ucar_video");
	// int coder = cv::CV_FOURCC('M', 'J', 'P', 'G');
	inputVideo.set(cv::CAP_PROP_FRAME_WIDTH,640);
	inputVideo.set(cv::CAP_PROP_FRAME_HEIGHT,480);
	double cap_fps = inputVideo.get(cv::CAP_PROP_FPS);
    cv::Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
	int check_timer = 0;
	
	while (inputVideo.grab()&&ros::ok()){
		cv::Mat image, imageCopy, imageFlip;
		inputVideo.retrieve(image);//抓取视频中的一张照片
		flip(image,imageFlip,1);//1代表水平方向旋转180度
		imageFlip.copyTo(imageCopy);
		cvtColor(imageCopy, imageCopy, COLOR_BGR2GRAY); 
		std::vector<int> ids;
		std::vector<std::vector<cv::Point2f> > corners;
		cv::aruco::detectMarkers(imageCopy, dictionary, corners, ids);//检测靶标
		if (ids.size() <= 0){
			check_timer++;
			if (check_timer > 10)
			{
				ROS_INFO("approach_process: Can't detect Marker.");
				// res.success = false;
				return false;
			}
			else
			{
				continue;
			}
		}
		std::vector<cv::Vec3d> rvecs, tvecs; //旋转矩阵rvecs和平移矩阵tvecs
		cv::aruco::estimatePoseSingleMarkers(corners, marer_size, cameraMatrix, distCoeffs, rvecs, tvecs);//求解Pose
		int id_id = 0;
		bool have_right_id = false;
		for(int i = 0; i < ids.size(); i ++)
		{
			if (ids[i] == id_to_find)
			{
				id_id = i;
				have_right_id = true;
				break;
			}
		}
		if(!have_right_id){
			continue;
		}
		cv::Mat R_mat;
		cv::Rodrigues(rvecs[id_id],R_mat);
		Eigen::Matrix3d matrix3;
		cv2eigen(R_mat,matrix3);
		//mark_pose_in_camera 
		Eigen::Vector3d T_mark_in_cam = Eigen::Vector3d(tvecs[id_id][0]/1000.0, tvecs[id_id][1]/1000.0, tvecs[id_id][2]/1000.0); //camera frame 下 marker的 平移
		Eigen::Quaterniond Q_mark_in_cam(matrix3); //camera frame 下 marker的 旋转
		// tf::Quaternion quat(Q_mark_in_cam.x(),Q_mark_in_cam.y(),Q_mark_in_cam.z(),Q_mark_in_cam.w());
		
		//goal_pose_in_mark 
		Eigen::Vector3d T_goal_in_mark = Eigen::Vector3d(0.0, 0, d_x); //mark frame 下 goal的 平移
		Eigen::Quaterniond Q_goal_in_mark =                          //mark frame 下 goal的 旋转
		Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ()) * 
		Eigen::AngleAxisd( 3.14159/2, Eigen::Vector3d::UnitY()) * 
		Eigen::AngleAxisd(-3.14159/2, Eigen::Vector3d::UnitX());
		
		//camera_pose_in_base 
		Eigen::Vector3d    T_camera_in_base = Eigen::Vector3d(0.15, 0.0, 0.15); //mark frame 下 goal的 平移
		Eigen::Quaterniond Q_camera_in_base =                          //mark frame 下 goal的 旋转
		Eigen::AngleAxisd(-3.14159*90.0/180.0, Eigen::Vector3d::UnitZ()) * 
		Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) * 
		Eigen::AngleAxisd(-3.14159*110.0/180.0, Eigen::Vector3d::UnitX());

		//mark_pose_in_base 
		Eigen::Vector3d T_goal_in_cam;
		T_goal_in_cam  = Q_mark_in_cam    * T_goal_in_mark + T_mark_in_cam;
		T_goal_in_base = Q_camera_in_base * T_goal_in_cam  + T_camera_in_base;           // position
		Eigen::Quaterniond Q_goal_in_base = Q_camera_in_base * Q_mark_in_cam * Q_goal_in_mark;
		tf::Quaternion quat_goal_in_base(Q_goal_in_base.x(),Q_goal_in_base.y(),Q_goal_in_base.z(),Q_goal_in_base.w());
		double roll, pitch, yaw;//定义存储r\p\y的容器
		tf::Matrix3x3(quat_goal_in_base).getRPY(roll, pitch, yaw);//进行转换
		std::cout << "Angle_goal_in_base(roll, pitch, yaw): ("<< roll/3.14159*180 <<", " << pitch/3.14159*180 <<", "<< yaw/3.14159*180 <<") "<< std::endl;
		Angle_goal_in_base << roll,pitch,yaw;
		break;
	}
        inputVideo.release();
	return true;
}

bool approach_process(std_srvs::Trigger::Request  &req,
         		      std_srvs::Trigger::Response &res)
{
	ROS_INFO("approach_process: receive approach request.");
	//test------
	// res.success = true;
	// return true;
	//test------
	
	Eigen::Vector3d T_goal_in_base;
	Eigen::Vector3d Angle_goal_in_base;
	bool pose_accept;
	int  move_timer = 0;
	while (ros::ok()&&!pose_accept)
	{
		move_timer ++ ;
		bool result;
		result = getGoalPose(T_goal_in_base, Angle_goal_in_base);
		if(result == false){//检测失败
			res.success = false;
			res.message = "failed.";
			return true;
		}

		cout << "T_goal_in_base" << T_goal_in_base.transpose() << endl;
		cout << "Angle_goal_in_base" << Angle_goal_in_base.transpose() << endl;
		//pose正确（在误差范围内）
		if (T_goal_in_base[0]     <  xy_goal_tolerance &&
		    T_goal_in_base[1]     <  xy_goal_tolerance &&
			Angle_goal_in_base[2] < yaw_goal_tolerance)
		{
			ROS_INFO("goal arrived.");
			res.success = true;
			res.message = "goal arrived.";
			return true;
		}
		else
		{
			// cmd_move(T_goal_in_base,Angle_goal_in_base);
			ez_cmd_move(T_goal_in_base,Angle_goal_in_base);
		}
		if (move_timer > 5)
		{
			res.success = false;
			res.message = "tried.";
			return true;
		}
	}
}

int main(int argc, char *argv[])
{
	ros::init(argc, argv, "approach_server");
	ros::NodeHandle n;
	ros::ServiceServer approach_service = n.advertiseService("approach_server", approach_process);
	ros::Subscriber sub = n.subscribe("/odom", 1, odomCallback);
	ROS_INFO("approach_server ready.");
	ros::AsyncSpinner spinner(2);
        spinner.start();
        ros::waitForShutdown();
	return 0;
}
