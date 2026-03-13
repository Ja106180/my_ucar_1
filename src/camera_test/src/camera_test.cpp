#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <iostream>
int main(int argc, char **argv)
{
	ros::init(argc, argv, "camera_test");
	cv::VideoCapture capture(0);
	if(!capture.isOpened())
	{
		std::cout << "Camera Read Failed !" << std::endl;
		return -1;
	}//if
	cv::Mat frame;
	cv::namedWindow("video test");
	while(1)
	{
		capture >> frame;

		imshow("video test",frame);
		if(cv::waitKey(30) == 'q')
		{
			cv::destroyWindow("video test");
			capture.release();
		}//if
	}//while
	ros::spin();
	return 0;
}
