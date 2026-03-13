#include <ucar_controller/base_driver.h>

namespace ucarController
{
baseBringup::baseBringup() :x_(0), y_(0), th_(0)
{
  ros::NodeHandle pravite_nh("~");
  pravite_nh.param("provide_odom_tf", provide_odom_tf_,true);
  pravite_nh.param("vel_topic", vel_topic_,std::string("/cmd_vel"));///smooth_cmd_vel
  
  pravite_nh.param("joy_topic",  joy_topic_, std::string("/joy"));
  pravite_nh.param("odom_topic", odom_topic_,std::string("/odom"));
  pravite_nh.param("battery_topic", battery_topic_,std::string("/battery_state"));
  //serial
  pravite_nh.param("port", port_, std::string("/dev/aibase"));
  pravite_nh.param("baud", baud_, 115200);                
  pravite_nh.param("serial_timeout", serial_timeout_, 50);//ms
  pravite_nh.param("rate", rate_, 20);                    //hz
  pravite_nh.param("duration", duration_, 0.01);
  pravite_nh.param("cmd_dt_threshold", cmd_dt_threshold_, 0.2);
  
  pravite_nh.param("base_frame", base_frame_, std::string("base_footprint"));
  pravite_nh.param("odom_frame", odom_frame_, std::string("odom"));

  pravite_nh.param("encode_resolution", encode_resolution_, 270);  //   
  pravite_nh.param("wheel_radius", wheel_radius_, 0.0495);  //   m
  pravite_nh.param("period", period_, 50.0); //ms
  pravite_nh.param("base_shape_a", base_shape_a_, 0.1125);  //   m
  pravite_nh.param("base_shape_b", base_shape_b_, 0.1055);  //   m

  pravite_nh.param("linear_speed_max",   linear_speed_max_, 3.0);  //   m/s
  pravite_nh.param("angular_speed_max", angular_speed_max_, 3.14);// rad/s
  pravite_nh.setParam("linear_speed_max" ,linear_speed_max_);
  pravite_nh.setParam("angular_speed_max",angular_speed_max_);

  pravite_nh.param("Mileage_file_name", Mileage_file_name_, std::string("car_Mileage_info.txt"));//
  Mileage_file_name_ = ros::package::getPath("ucar_controller") + std::string("/log_info/") + Mileage_file_name_;

  pravite_nh.param("debug_log", debug_log_, true);//  true rosinfo 等等  打印log数据

  read_first_ = false;
  controll_type_ = MOTOR_MODE_CMD; // 1:vel_mode 0:joy_node
  linear_gain_   = 0.3;
  twist_gain_    = 0.7;
  linear_speed_min_  = 0;
  angular_speed_min_ = 0;
  current_battery_percent_ = -1;
  led_mode_type_   = 0;
  led_frequency_   = 0;
  led_red_value_   = 0;
  led_green_value_ = 0;
  led_blue_value_  = 0;

  getMileage();

  odom_pub_    = nh_.advertise<nav_msgs::Odometry>(odom_topic_.c_str(),10);
  battery_pub_ = nh_.advertise<sensor_msgs::BatteryState>(battery_topic_.c_str(),10);
  vel_sub_     = nh_.subscribe<geometry_msgs::Twist>(vel_topic_.c_str(), 1, &baseBringup::velCallback,this);
  joy_sub_     = nh_.subscribe<sensor_msgs::Joy>(joy_topic_.c_str(),     1, &baseBringup::joyCallback,this);
  move_to_server_     = nh_.advertiseService("vel_dist_move", &baseBringup::moveToCB, this);
  move_by_server_     = nh_.advertiseService("time_move", &baseBringup::moveByCB, this);
  stop_move_server_   = nh_.advertiseService("stop_move", &baseBringup::stopMoveCB, this);
  set_max_vel_server_ = nh_.advertiseService("set_max_vel", &baseBringup::setMaxVelCB, this);
  get_max_vel_server_ = nh_.advertiseService("get_max_vel", &baseBringup::getMaxVelCB, this);
  get_battery_state_server_ = nh_.advertiseService("get_battery_state", &baseBringup::getBatteryStateCB, this);
  set_led_server_     = nh_.advertiseService("set_led_light", &baseBringup::setLEDCallBack, this);
  
  try
  {
    serial_.setPort(port_); 
    serial_.setBaudrate(baud_); 
    serial_.setFlowcontrol(serial::flowcontrol_none);
    serial_.setParity(serial::parity_none);//default is parity_none
    serial_.setStopbits(serial::stopbits_one);
    serial_.setBytesize(serial::eightbits);
    serial::Timeout time_out = serial::Timeout::simpleTimeout(serial_timeout_); 
    serial_.setTimeout(time_out); 
    serial_.open(); 
  }
  catch (serial::IOException& e)
  {
    ROS_ERROR_STREAM("Unable to open port "); 
    exit(0); 
  }
  if(serial_.isOpen()) 
  { 
    ROS_INFO_STREAM("Serial Port initialized"); 
  }else{ 
    ROS_ERROR_STREAM("Unable to initial Serial port "); 
    exit(0);
  } 
  current_time_ = ros::Time::now();
  last_time_    = ros::Time::now();
  
  writeThread_   = new boost::thread(boost::bind(&baseBringup::writeLoop,   this));
  processThread_ = new boost::thread(boost::bind(&baseBringup::processLoop, this));

  ros::AsyncSpinner spinner(2);
  spinner.start();
  // ros::spin();
  // writeThread_->join();
  // processThread_->join();
  ROS_INFO("ucarController Ready!");
  ros::waitForShutdown();
}

void baseBringup::writeLoop()
{
  ROS_INFO("baseBringup::writeLoop: start");
  int led_timer = 0;
  ros::Rate loop_rate(rate_);
  while(ros::ok()&&serial_.isOpen())
  {
    boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
    int cur_controll_type = controll_type_;
    lock.unlock();
    double linear_x;
    double linear_y;
    double angular_z;
    switch (cur_controll_type)
    {
      case MOTOR_MODE_JOY:{
        lock.lock();
        linear_x  = joy_linear_x_;
        linear_y  = joy_linear_y_;
        angular_z = joy_angular_z_;
        lock.unlock();
        break;
      }
      case MOTOR_MODE_CMD:{
        lock.lock();
        double dt = (ros::Time::now() - last_cmd_time_).toSec();
        if (dt > cmd_dt_threshold_)
        {
          linear_x  = 0;
          linear_y  = 0;
          angular_z = 0;
        }        
        else
        {
          linear_x  = cmd_linear_x_;
          linear_y  = cmd_linear_y_;
          angular_z = cmd_angular_z_;
        }
        lock.unlock();
        break;
      }
      case MOTOR_MODE_MOVE:{
        lock.lock();
        linear_x  = move_linear_x_;
        linear_y  = move_linear_y_;
        angular_z = move_angular_z_;
        lock.unlock();
        break;
      }
      default:
        ROS_ERROR("base_driver-writeLoop: controll_type_ error!");
        break;
    }
    double vw1 = linear_x - linear_y - angular_z* (base_shape_a_ + base_shape_b_);
    double vw2 = linear_x + linear_y + angular_z* (base_shape_a_ + base_shape_b_);
    double vw3 = linear_x - linear_y + angular_z* (base_shape_a_ + base_shape_b_);
    double vw4 = linear_x + linear_y - angular_z* (base_shape_a_ + base_shape_b_);
    lock.lock();
    pack_write_.write_tmp[0] = 0x63;
    pack_write_.write_tmp[1] = 0x75;
    pack_write_.pack.ver     = 0;                 // 0x00  version
    pack_write_.pack.len     = 11; // motor + led 
    // pack_write_.pack.sn_num  = write_sn_++;
    pack_write_.pack.data.pluse_w1 = -period_/1000.0*vw1*(encode_resolution_/(2.0*Pi*wheel_radius_));
    pack_write_.pack.data.pluse_w2 =  period_/1000.0*vw2*(encode_resolution_/(2.0*Pi*wheel_radius_));
    pack_write_.pack.data.pluse_w3 = -period_/1000.0*vw4*(encode_resolution_/(2.0*Pi*wheel_radius_));
    pack_write_.pack.data.pluse_w4 =  period_/1000.0*vw3*(encode_resolution_/(2.0*Pi*wheel_radius_));
    //LED value
    int cur_led_mode = led_mode_type_;
    lock.unlock();
    led_timer++;
    switch (cur_led_mode)
    {
      // case LED_MODE_NORMAL:
      case ucar_controller::SetLEDMode::Request::MODE_NORMAL : 
      {
        lock.lock();
        pack_write_.pack.red_value   = (int)led_red_value_;
        pack_write_.pack.green_value = (int)led_green_value_;
        pack_write_.pack.blue_value  = (int)led_blue_value_;
        lock.unlock();
        break;
      }
      case ucar_controller::SetLEDMode::Request::MODE_BLINK:
      {
        double t = (double)led_timer/(double)rate_;
        lock.lock();
        // double t = (int)ros::Time::now().toSec();
        double f = led_frequency_;
        int blink = (int)(2.0*t*f)%2;
        pack_write_.pack.red_value   = led_red_value_   * blink;
        pack_write_.pack.green_value = led_green_value_ * blink;
        pack_write_.pack.blue_value  = led_blue_value_  * blink;
        lock.unlock();
        break;
      }
      case ucar_controller::SetLEDMode::Request::MODE_BREATH:
      {
        double t = ros::Time::now().toSec();
        lock.lock();
        // double t = (double)led_timer/(double)rate_;
        double w = 2 * Pi * led_frequency_;
        pack_write_.pack.red_value   = 0.5 * (led_red_value_   + led_red_value_   * sin(w * t));
        pack_write_.pack.green_value = 0.5 * (led_green_value_ + led_green_value_ * sin(w * t));
        pack_write_.pack.blue_value  = 0.5 * (led_blue_value_  + led_blue_value_  * sin(w * t));
        lock.unlock();
        break;
      }
      default:{
        lock.lock();
        pack_write_.pack.red_value   = (int)led_red_value_;
        pack_write_.pack.green_value = (int)led_green_value_;
        pack_write_.pack.blue_value  = (int)led_blue_value_;
        lock.unlock();
        break;
      }
    }
    lock.lock();
    setWriteCS(WRITE_MSG_LONGTH);
    size_t pack_write_s = serial_.write(pack_write_.write_tmp,WRITE_MSG_LONGTH);
    lock.unlock();
    if(debug_log_){
      cout << "write buf:" << endl;
      for (size_t i = 0; i < WRITE_MSG_LONGTH; i++)
      {
        cout << std::hex << (int)pack_write_.write_tmp[i] << " ";
      }
      cout << std::dec << endl;
    }
    loop_rate.sleep();
  }  
}

baseBringup::~baseBringup()
{
  if( serial_.isOpen() )   
    serial_.close();
}

bool baseBringup::getBatteryStateCB(ucar_controller::GetBatteryInfo::Request &req,
                                    ucar_controller::GetBatteryInfo::Response &res)
{
  if (current_battery_percent_ == -1)  //初始值为 -1. 即没有获取到电量
  {
    res.battery_state.power_supply_status     = 0; // UNKNOWN
    res.battery_state.power_supply_health     = 0; // UNKNOWN
    res.battery_state.power_supply_technology = 0; // UNKNOWN
    boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
    res.battery_state.percentage = current_battery_percent_;
    lock.unlock();
    return true;
  }
  else
  {
    res.battery_state.power_supply_status     = 2; // 放电中 即正在运行
    res.battery_state.power_supply_health     = 1; // 良好
    res.battery_state.power_supply_technology = 0; // UNKNOWN
    res.battery_state.present    = true;           // 存在电池
    boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
    res.battery_state.percentage = current_battery_percent_; // 电池电量百分比
    lock.unlock(); 
    return true;
  }
}

bool baseBringup::setLEDCallBack(ucar_controller::SetLEDMode::Request &req, 
                                 ucar_controller::SetLEDMode::Response &res)
{
  if (!read_first_)
  {
    res.success = false;
    res.message = "Can't connect base's MCU."; 
    return true;
  }
  else
  {
    boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
    led_mode_type_   = req.mode_type;
    led_frequency_   = req.frequency;
    led_red_value_   = req.red_value;
    led_green_value_ = req.green_value;
    led_blue_value_  = req.blue_value;
    lock.unlock();
    res.success = true;
    res.message = "Set LED success.";
    return true;
  }
}


bool baseBringup::getMaxVelCB(ucar_controller::GetMaxVel::Request &req, ucar_controller::GetMaxVel::Response &res)
{
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_);
  res.max_linear_velocity  = linear_speed_max_ ;
  res.max_angular_velocity = angular_speed_max_;
  lock.unlock();
  return true;
}
bool baseBringup::setMaxVelCB(ucar_controller::SetMaxVel::Request &req, ucar_controller::SetMaxVel::Response &res)
{
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  linear_speed_max_  = req.max_linear_velocity ;
  angular_speed_max_ = req.max_angular_velocity;
  ros::NodeHandle pravite_nh("~");
  pravite_nh.setParam("linear_speed_max",linear_speed_max_);
  pravite_nh.setParam("angular_speed_max",angular_speed_max_);
  lock.unlock();
  if (linear_speed_max_ == req.max_linear_velocity && angular_speed_max_ == req.max_angular_velocity)
  {
    res.success = true;
    res.message = "Max vel set successfully.";
    return true;
  }
  res.success = false;
  res.message = "Max vel set faild.";
  return true;
}
bool baseBringup::moveToCB(ucar_controller::MoveTo::Request &req, ucar_controller::MoveTo::Response &res){
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  //判断当前控制类型
  if (controll_type_ == MOTOR_MODE_JOY){
    res.success = false;
    res.message = "Can't move. In MOTOR_MODE_JOY";
    lock.unlock();
    return true;
  }
  else if (controll_type_ == MOTOR_MODE_MOVE)
  {
    res.success = false;
    res.message = "Can't move. Already in MOTOR_MODE_MOVE";
    lock.unlock();
    return true;
  }
  else if (controll_type_ == MOTOR_MODE_CMD)
  {
    if (debug_log_)
    {
      ROS_INFO("MOTOR_MODE_CMD --> MOTOR_MODE_MOVE");
    }
    controll_type_ = MOTOR_MODE_MOVE;
  }
  else
  {
    if (debug_log_)
    {
      ROS_ERROR("moveToCB(): controll_type_ error.");
    }
    res.success = false;
    res.message = "unknow error with controll_type.";
    lock.unlock();
    return true;
  }

  //request check
  if (req.velocity <= 0)
  {
    res.success = false;
    res.message = "Invalid move velocity. velocity must > 0";
    controll_type_ = MOTOR_MODE_CMD;
    lock.unlock();
    return true;
  }
  if (req.distance <= 0)
  {
    res.success = false;
    res.message = "Invalid move_ distance. distance must > 0";
    controll_type_ = MOTOR_MODE_CMD;
    lock.unlock();
    return true;
  }
  //初始运动统计值
  double linear_x  = 0;
  double linear_y  = 0;
  double angular_z = 0;
  double distance  = req.distance;
  switch (req.move_type)
  {
  case 0: // GOFORWARD
    if (req.velocity > linear_speed_max_)
    {
      linear_x =   linear_speed_max_;
    }
    else
    {
      linear_x =   req.velocity;
    }    
    break;
  case 1: // GOBACKWAWD
    if (req.velocity > linear_speed_max_)
    {
      linear_x =  -linear_speed_max_;
    }
    else
    {
      linear_x =  -req.velocity;
    }  
    break;
  case 2: // GOLEFT
    if (req.velocity > linear_speed_max_)
    {
      linear_y =   linear_speed_max_;
    }
    else
    {
      linear_y =   req.velocity;
    }  
    break;
  case 3: // GORIGHT
    if (req.velocity > linear_speed_max_)
    {
      linear_y =  -linear_speed_max_;
    }
    else
    {
      linear_y =  -req.velocity;
    }  
    break;
  case 4: // TURNLEFT
    if (req.velocity > angular_speed_max_)
    {
      angular_z =  angular_speed_max_;
    }
    else
    {
      angular_z =  req.velocity;
    }
    break;
  case 5: // TURNRIGHT
    if (req.velocity > angular_speed_max_)
    {
      angular_z = -angular_speed_max_;
    }
    else
    {
      angular_z = -req.velocity;
    }
    break;
  
  default:
    res.success = false;
    res.message = "invalid move type.";
    controll_type_ = MOTOR_MODE_CMD;
    lock.unlock();
    return true;
    // break;
  }
  //运动循环
  ros::Rate r(rate_);       // 50Hz
  double delta_t = serial_timeout_/1000; // 50ms
  lock.unlock();
  while (ros::ok())
  {
    lock.lock();
    //检测是否被打断
    if (controll_type_ != MOTOR_MODE_MOVE)
    {
      res.success = false;
      res.message = "move_to was be canceled by other operation.";
      controll_type_ = MOTOR_MODE_CMD;
      lock.unlock();
      return true;
    }
    
    // write_msg(linear_x, linear_y, angular_z);
    move_linear_x_  = linear_x;
    move_linear_y_  = linear_y;
    move_angular_z_ = angular_z;

    if      (req.move_type == 0||req.move_type == 1)
    {
      distance -= abs(current_odom_.twist.twist.linear.x)  * delta_t;
    }
    else if (req.move_type == 2||req.move_type == 3)
    {
      distance -= abs(current_odom_.twist.twist.linear.y)  * delta_t;
    }
    else if (req.move_type == 4||req.move_type == 5)
    {
      distance -= abs(current_odom_.twist.twist.angular.z) * delta_t;
    }
    std::cout << "distance: " << distance << std::endl;
    // std::cout << "current_odom: " << current_odom_ << std::endl;
    //move to finish
    if (distance <= 0.0){
      move_linear_x_  = 0;
      move_linear_y_  = 0;
      move_angular_z_ = 0;
      res.success = true;
      res.message = "move to finished.";
      controll_type_ = MOTOR_MODE_CMD;
      lock.unlock();
      return true;
		}
    lock.unlock();
    r.sleep();
  }
  lock.lock();
  controll_type_ = MOTOR_MODE_CMD;
  lock.unlock();
  return true;
}

bool baseBringup::moveByCB(ucar_controller::MoveBy::Request &req, ucar_controller::MoveBy::Response &res)
{
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  //判断当前控制类型
  if (controll_type_ == MOTOR_MODE_JOY){
    res.success = false;
    res.message = "Can't move. In MOTOR_MODE_JOY";
    lock.unlock();
    return true;
  }
  else if (controll_type_ == MOTOR_MODE_MOVE)
  {
    res.success = false;
    res.message = "Can't move. Already in MOTOR_MODE_MOVE";
    lock.unlock();
    return true;
  }
  else if (controll_type_ == MOTOR_MODE_CMD)
  {
    if (debug_log_)
    {
      ROS_INFO("MOTOR_MODE_CMD --> MOTOR_MODE_MOVE");
    }
    controll_type_ = MOTOR_MODE_MOVE;
  }
  else
  {
    if (debug_log_)
    {
      ROS_ERROR("moveToCB(): controll_type_ error.");
    }
    res.success = false;
    res.message = "unknow error with controll_type.";
    lock.unlock();
    return true;
  }

  //request check
  if (req.time <= 0)
  {
    res.success = false;
    res.message = "invalid time value. time must > 0";
    controll_type_ = MOTOR_MODE_CMD;
    lock.unlock();
    return true;
  }
  if (req.vel.linear.x == 0&&req.vel.linear.y == 0&&req.vel.angular.z == 0)
  {
    res.success = false;
    res.message = "invalid vel. vel can't be all 0.";
    controll_type_ = MOTOR_MODE_CMD;
    lock.unlock();
    return true;
  }
  lock.unlock();
  ros::Time start_time = ros::Time::now();
  ros::Rate r(20);       // 20Hz
  while (ros::ok())
  {
    lock.lock();
    //检测是否被打断
    if (controll_type_ != MOTOR_MODE_MOVE)
    {
      res.success = false;
      res.message = "Was be canceled by other operation.";
      controll_type_ = MOTOR_MODE_CMD;
      lock.unlock();
      return true;
    }
    
    move_linear_x_  = req.vel.linear.x;
    move_linear_y_  = req.vel.linear.y;
    move_angular_z_ = req.vel.angular.z;
		
    double dt = (ros::Time::now() - start_time).toSec();
    if (dt > req.time)
    {
      move_linear_x_  = 0;
      move_linear_y_  = 0;
      move_angular_z_ = 0;
      res.success = true;
      res.message = "time move finished ";
      controll_type_ = MOTOR_MODE_CMD;
      lock.unlock();
      return true;
    }
    lock.unlock();
    r.sleep();
  }
  return true;
}

bool baseBringup::stopMoveCB(std_srvs::Trigger::Request &req, std_srvs::Trigger::Response &res)
{
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  //判断当前控制类型
  if (controll_type_ != MOTOR_MODE_MOVE){
    res.success = false;
    res.message = "Not in MOTOR_MODE_MOVE.";
    lock.unlock();
    return true;
  }
  else{
    move_linear_x_  = 0;
    move_linear_y_  = 0;
    move_angular_z_ = 0;
    res.success = true;
    res.message = "Move stopped ";
    controll_type_ = MOTOR_MODE_CMD;
    lock.unlock();
    return true;
  }
}

void baseBringup::processLoop()
{
  ROS_INFO("baseBringup::processLoop: start");
  ros::Rate loop_rate(rate_);
  uint8_t check_head_last[1]    = {0xFF};
  uint8_t check_head_current[1] = {0xFF};
  while(ros::ok()){
    if (!serial_.isOpen())
    {
      ROS_ERROR("serial unopen");
    }
    ros::Time time_pl_begin = ros::Time::now();
    while(ros::ok()) //check pack head loop
    {                        
      ros::Time time_hc_begin = ros::Time::now();
      // cout << "check pack head loop" << endl;
      
      size_t head_s = serial_.read(check_head_current,1);
      if(debug_log_){
        // cout << "head_s: " << head_s << endl;
        // cout << "check_head_current: " << hex << (int)check_head_current[0] << dec << endl;
      }
      if (check_head_last[0] == 0x63 && check_head_current[0] == 0x76)
      {
        boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
        pack_read_.read_msg.head[0] = check_head_last[0];
        pack_read_.read_msg.head[1] = check_head_current[0];
        check_head_last[0] = 0xFF;
        lock.unlock();
        break;
      }
      check_head_last[0] = check_head_current[0];
      ros::Duration(duration_).sleep();
    }
    size_t res = serial_.read(pack_read_.read_msg.read_msg,READ_DATA_LONGTH);
    if(debug_log_){
      cout << "serial_read: " <<endl;
      for (size_t i = 0; i < READ_MSG_LONGTH; i++)
      {
        cout << std::hex << (int)pack_read_.read_tmp[i] << " ";
      }
      cout << std::dec << endl;
    }
    if(!checkCS(READ_MSG_LONGTH)){
      ROS_WARN("check cs error");
    }else{
      processBattery();
      processOdometry();
    }
    
    if(!read_first_){
      read_first_ = true;
    }
    loop_rate.sleep(); 
  }
}
void baseBringup::setWriteCS(int len)
{
	uint8_t ck = 0x00;
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
	for (size_t i = 0; i < len - 1; i++)
	{
		ck += pack_write_.write_tmp[i];
	}
	pack_write_.write_tmp[len - 1] = ck;
  lock.unlock();
}

void baseBringup::joyCallback(const sensor_msgs::Joy::ConstPtr& msg){
  if(debug_log_){
    std::cout << "joyCallback" << std::endl;
  }
  //mode_switch 
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  if (msg->buttons[0]==1)//turn off joy mode
  {
    controll_type_ = MOTOR_MODE_CMD;
    std::cout << "controll_type_ turn to MOTOR_MODE_CMD:" << controll_type_ << std::endl;

  }
  else if (msg->buttons[1] == 1)//turn on joy mode
  {
    controll_type_ = MOTOR_MODE_JOY;
    std::cout << "controll_type_ turn to MOTOR_MODE_JOY:" << controll_type_ << std::endl;
  }
  
  //set speed 
  if (msg->axes[6] == 1)        //twist_speed down
  {
    if(debug_log_){
      std::cout << "twist_speed down" << std::endl;
    }
    twist_gain_ -= 0.1;

  }else if(msg->axes[6] == -1)  //twist_speed up
  {
    if(debug_log_){
      std::cout << "twist_speed up" << std::endl;
    }
    twist_gain_ += 0.1;
  }
  if (msg->axes[7] == -1)      //linear_speed down
  {
    if(debug_log_){
      std::cout << "linear_speed down" << std::endl;
    }
    linear_gain_ -= 0.1;
  }else if(msg->axes[7] == 1)  //linear_speed up
  {
    if(debug_log_){
      std::cout << "linear_speed up" << std::endl;
    }
    linear_gain_ += 0.1;
  }
  //write speed
  double linear_x  = linear_gain_ * msg->axes[1];  // linear_gain_ = 0.3
  double linear_y  = linear_gain_ * msg->axes[0];  // twist_gain_  = 0.2  
  double angular_z = twist_gain_  * msg->axes[2];  // msg->axes[]  = [-1,1]
  if(linear_x > linear_speed_max_)
    linear_x = linear_speed_max_;
  else if(linear_x < -linear_speed_max_)
    linear_x = -linear_speed_max_;
  
  if(linear_y > linear_speed_max_)
    linear_y = linear_speed_max_;
  else if(linear_y < -linear_speed_max_)
    linear_y = -linear_speed_max_;
  
  if(angular_z > angular_speed_max_)
    angular_z = angular_speed_max_;
  else if(angular_z < -angular_speed_max_)
    angular_z = -angular_speed_max_;

  if (debug_log_){
    cout << "linear_x=" << linear_x << "linear_y=" << linear_y << "angular_z=" << angular_z << endl;
  }  
  joy_linear_x_  =  linear_x;
  joy_linear_y_  =  linear_y;
  joy_angular_z_ =  angular_z;
  lock.unlock();
  return;
}

void baseBringup::velCallback(const geometry_msgs::Twist::ConstPtr& msg)
{
  if (controll_type_ != MOTOR_MODE_CMD)
  {
    return;
  }
  if(debug_log_){
    std::cout << "vel mode" << std::endl;
  }

  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  
  double linear_x;
  double linear_y;
  double angular_z;

  if(msg -> linear.x > linear_speed_max_)
    linear_x = linear_speed_max_;
  else if(msg -> linear.x < -linear_speed_max_)
    linear_x = -linear_speed_max_;
  else
    linear_x = msg -> linear.x;
  
  if(msg -> linear.y > linear_speed_max_)
    linear_y = linear_speed_max_;
  else if(msg -> linear.y < -linear_speed_max_)
    linear_y = -linear_speed_max_;
  else
    linear_y = msg -> linear.y;

  if(msg -> angular.z > angular_speed_max_)
    angular_z = angular_speed_max_;
  else if(msg -> angular.z < -angular_speed_max_)
    angular_z = -angular_speed_max_;
  else
    angular_z = msg -> angular.z;

  // lock.lock();
  cmd_linear_x_  =  linear_x;
  cmd_linear_y_  =  linear_y;
  cmd_angular_z_ =  angular_z;
  last_cmd_time_ = ros::Time::now();
  lock.unlock();
  return;
}

bool baseBringup::checkCS(int len){
  uint8_t ck = 0;
	for (size_t i = 0; i < len - 1; i++)
	{
		ck += pack_read_.read_tmp[i];
	}
  return pack_read_.read_tmp[len - 1] == ck;
  // return true;
}

void baseBringup::processBattery()
{
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  current_battery_percent_ = (int)pack_read_.pack.battery_percent;
  lock.unlock();
  sensor_msgs::BatteryState battery_msg;
  battery_msg.power_supply_status     = 2; // 放电中 即正在运行
  battery_msg.power_supply_health     = 1; // 良好
  battery_msg.power_supply_technology = 0; // UNKNOWN
  battery_msg.present    = true;           // 存在电池
  battery_msg.percentage = current_battery_percent_; // 电池电量百分比
  battery_pub_.publish(battery_msg);
}

void baseBringup::processOdometry(){
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  current_time_ = ros::Time::now();
  double dt = (current_time_ - last_time_).toSec();		/* compute odometry in a typical way given the velocities of the robot */
  last_time_ = current_time_;							/* time and duration objects can also be turned into floating point seconds */
  lock.unlock();
  double vw1,vw2,vw3,vw4;
  vw1 = -pack_read_.pack.data.pluse_w1 * 2 * Pi * wheel_radius_ / (encode_resolution_ * period_/1000.0);
  vw2 =  pack_read_.pack.data.pluse_w2 * 2 * Pi * wheel_radius_ / (encode_resolution_ * period_/1000.0);
  vw4 = -pack_read_.pack.data.pluse_w3 * 2 * Pi * wheel_radius_ / (encode_resolution_ * period_/1000.0);
  vw3 =  pack_read_.pack.data.pluse_w4 * 2 * Pi * wheel_radius_ / (encode_resolution_ * period_/1000.0);
  // cout << "wheel_vel = "<< vw1 <<" " << vw2 << " " << vw3 << " " << vw4 << endl;
  // cout << -pack_read_.pack.data.pluse_w1 << pack_read_.pack.data.pluse_w2 
  //      << -pack_read_.pack.data.pluse_w3 << pack_read_.pack.data.pluse_w4 << endl;

  double Vx,Vy,Vth;
  Vx  = ( vw1+vw2+vw3+vw4)/4;
  Vy  = (-vw1+vw2-vw3+vw4)/4;
  Vth = (-vw1+vw2+vw3-vw4)/(4*(base_shape_a_+base_shape_b_));
  // cout << Vx <<" "<< Vy <<" " << Vth <<endl;

  double delta_x = (Vx * cos(th_) - Vy * sin(th_)) * dt;
  double delta_y = (Vx * sin(th_) + Vy * cos(th_)) * dt;
  double delta_th = Vth * dt;
  lock.lock();
  x_  += delta_x;
  y_  += delta_y;
  th_ += delta_th;
  lock.unlock();
  nav_msgs::Odometry odom_tmp;
  // geometry_msgs::Quaternion odom_quat;
  odom_tmp.header.stamp = ros::Time::now();
  odom_tmp.header.frame_id = odom_frame_.c_str();
  odom_tmp.child_frame_id  = base_frame_.c_str();
  odom_tmp.pose.pose.position.x = x_;
  odom_tmp.pose.pose.position.y = y_;
  odom_tmp.pose.pose.position.z = 0.0;
  geometry_msgs::Quaternion odom_quat = tf::createQuaternionMsgFromYaw(th_);
  odom_tmp.pose.pose.orientation = odom_quat;
  if (!Vx||!Vy||!Vth){
    odom_tmp.pose.covariance = ODOM_POSE_COVARIANCE;
  }else{
    odom_tmp.pose.covariance = ODOM_POSE_COVARIANCE2;
  }
  odom_tmp.twist.twist.linear.x  = Vx;
  odom_tmp.twist.twist.linear.y  = Vy;
  odom_tmp.twist.twist.linear.z  = 0.0;
  odom_tmp.twist.twist.angular.x = 0.0;
  odom_tmp.twist.twist.angular.y = 0.0;
  odom_tmp.twist.twist.angular.z = Vth;
  if (!Vx||!Vy||!Vth){
    odom_tmp.twist.covariance = ODOM_TWIST_COVARIANCE;
  }else{
    odom_tmp.twist.covariance = ODOM_TWIST_COVARIANCE2;
  }
  odom_pub_.publish(odom_tmp);
  
  lock.lock();
  current_odom_ = odom_tmp;
  lock.unlock();

  if (ros::param::has("publish_odom_tf"))
  {
    ros::param::get("publish_odom_tf", provide_odom_tf_);
  }
  
  if(provide_odom_tf_)
  {
    geometry_msgs::TransformStamped odom_trans;     /* first, we'll publish the transform over tf */
    odom_trans.header.stamp = ros::Time::now();
    odom_trans.header.frame_id = odom_frame_.c_str();
    odom_trans.child_frame_id  = base_frame_.c_str();
    odom_trans.transform.translation.x = x_;
    odom_trans.transform.translation.y = y_;
    odom_trans.transform.translation.z = 0.0;
    odom_trans.transform.rotation = odom_quat;
    odom_broadcaster_.sendTransform(odom_trans);    /* send the transform */
  }
  updateMileage(odom_tmp.twist.twist.linear.x,odom_tmp.twist.twist.linear.y,dt);
}

bool baseBringup::getMileage(){
  std::fstream fin;
  std::string str_in;
  std::stringstream ss;
	fin.open(Mileage_file_name_.c_str());
  if (!fin.fail()){
      fin >> str_in;
			ss << str_in;
			ss >> Mileage_sum_;
			ss.clear();
			fin.close();
  }
  else{
		ROS_ERROR("read Mileage file error, creat a new file! \n");
		FILE* t = std::fopen(Mileage_file_name_.c_str(), "w");
		if (t){
				std::fprintf(t," ");
				std::fclose(t);
        Mileage_sum_ = 0.0;
			}
			else{
        std::cout<< "error can't creat new file!\n"<< std::endl;
        return false;
      }
	}
}

bool baseBringup::updateMileage(double vx, double vy, double dt){
  double speed  = sqrt(vx*vx + vy*vy);
  boost::unique_lock<boost::recursive_mutex> lock(Control_mutex_); 
  Mileage_sum_ += speed * dt;
  lock.unlock();
  FILE* fout = std::fopen(Mileage_file_name_.c_str(), "w");
  if (fout)
	{
		std::fprintf(fout,"%lf\n",Mileage_sum_);
		std::fclose(fout);
	}
  ros::NodeHandle pravite_nh("~");
  pravite_nh.setParam("Mileage_sum",Mileage_sum_);
  return true;
}

void baseBringup::callHandle()
{
  serial_.open();
}

}//namespace ucarController

int main(int argc, char** argv)
{
  ros::init(argc, argv, "base_bringup");
  ucarController::baseBringup bp;

  return 0;
}
