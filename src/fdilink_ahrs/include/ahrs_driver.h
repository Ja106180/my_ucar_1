#ifndef BASE_DRIVER_H_
#define BASE_DRIVER_H_

#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include <iostream>
#include <serial/serial.h> //ROS的串口包 http://wjwwood.io/serial/doc/1.1.0/index.html
#include <math.h>
#include <fstream>
#include <fdilink_data_struct.h>
#include <sensor_msgs/Imu.h>
#include <boost/thread.hpp>
#include <string>
#include <ros/package.h>
#include <crc_table.h>

using namespace std;
// using namespace boost::asio;


namespace FDILink
{
#define FRAME_HEAD 0xfc
#define FRAME_END 0xfd
#define TYPE_AHRS 0x41
#define TYPE_INSGPS 0x42
#define TYPE_GROUND 0xf0
#define AHRS_LEN 0x30   //48
#define INSGPS_LEN 0x54 //84
#define pi 3.1415926

// #define READ_DATA_LONGTH 16
// #define WRITE_DATA_LONGTH 8
// #define READ_MSG_LONGTH 13
// #define READ_DATA_LONGTH 11
// #define WRITE_MSG_LONGTH 13
// #define CS_LONGTH 1
#define ORIENTATION_COV {0, 0, 0,\
                          0, 0, 0,\
                          0, 0, 0}
class ahrsBringup
{
public:
  ahrsBringup();
  ~ahrsBringup();
  void processLoop();
  bool checkCS8(int len);
  bool checkCS16(int len);
  void checkSN(int type);
  ros::NodeHandle nh_;

private:
  bool if_debug_;
  //sum info
  int sn_lost_ = 0;
  int crc_error_ = 0;
  uint8_t read_sn_ = 0;
  bool frist_sn_;

  //serial
  serial::Serial serial_; //声明串口对象
  std::string serial_port_;
  int serial_baud_;
  int serial_timeout_;
  //data
  FDILink::ahrs_frame_read ahrs_frame_;
  FDILink::insgps_frame_read insgps_frame_;

  //frame name
  string imu_frame_;

  //topic
  string imu_topic_;
  
  //Publisher
  ros::Publisher imu_pub_;

}; //ahrsBringup
} // namespace FDILink

#endif