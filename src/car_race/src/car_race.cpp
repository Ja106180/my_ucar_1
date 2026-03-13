#include <ros/ros.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <actionlib/client/simple_action_client.h>
#include <tf/transform_datatypes.h>
#include <std_msgs/Int8.h>
#include <std_srvs/Trigger.h>
#include <boost/thread.hpp>
#include <sstream>
// #include <car_race/SendRaceMission.h>

void spinThread(){
  ros::spin();
}
// typedef actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> MoveBaseClient;

class CarRace
{
private:
  
public:
  CarRace();
  ~CarRace(){}
  ros::NodeHandle nh_;
  ros::Publisher  pub_;
  ros::Subscriber mission_sub_;
  ros::Subscriber msg_sub_;
  ros::ServiceClient approach_client_;
  ros::ServiceServer car_race_svr_;
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> *MBC_ptr_;
  bool if_arrived_mission_point_ = false;
  bool if_arrived_classification_point_ = false;
  
  int mission_type_ = 0;
  bool if_arm_finished_ = false;
  move_base_msgs::MoveBaseGoal  mission_point, classification_point, end_point;
  
  void missionCallBack( std_msgs::Int8 msg){
    ROS_INFO("mission_type is [%d]", msg.data);
    mission_type_ = msg.data;
  }
  void msgCallBack( std_msgs::Int8 msg){
    ROS_INFO("msg is [%d]", msg.data);
    if (msg.data == 1)
    {
      if_arm_finished_ = true;
    }
  }
  // bool sendMissionCallBack(car_race::SendRaceMission::Request  &req,
  //        		      car_race::SendRaceMission::Response &res)
  // {
  //   mission_type_ = req.mission_type;
  //   res.success = true;
  //   res.message = "Mission get!";
  //   return true;
  // }

  // boost::thread spin_thread = boost::thread(boost::bind(&spinThread));
};

CarRace::CarRace()
{
  pub_ = nh_.advertise<std_msgs::Int8>("ucar_msg", 10);
  mission_sub_ = nh_.subscribe("mission", 10, &CarRace::missionCallBack, this);
  msg_sub_     = nh_.subscribe("arm_msg"    , 10, &CarRace::msgCallBack, this);
  // mission_svr_ = nh_.advertiseService("send_mission", 10, &CarRace::sendMissionCallBack, this);

  approach_client_ = nh_.serviceClient<std_srvs::Trigger >("/approach_server");
  // map_sub_ = n.subscribe("map", 1, &MapGenerator::mapCallback, this);
  mission_point.target_pose.header.frame_id = "map";
  mission_point.target_pose.pose.position.x = 0.768;
  mission_point.target_pose.pose.position.y = -1.112;
  mission_point.target_pose.pose.orientation = tf::createQuaternionMsgFromYaw(1.489);
  //classification_point
  classification_point.target_pose.header.frame_id = "map";
  classification_point.target_pose.pose.position.x = 2.716;
  classification_point.target_pose.pose.position.y = 0.862;
  classification_point.target_pose.pose.orientation = tf::createQuaternionMsgFromYaw(1.565);
  // end_point
  end_point.target_pose.header.frame_id = "map";
  end_point.target_pose.pose.position.x = 0.364;
  end_point.target_pose.pose.position.y = -0.695;
  end_point.target_pose.pose.orientation = tf::createQuaternionMsgFromYaw(-3.112);
  

  boost::thread spin_thread = boost::thread(boost::bind(&spinThread));
  MBC_ptr_ = new actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>("move_base",true);
  //give some time for connections to register
  sleep(2.0);
  ROS_INFO("CarRace, Ready.");
  //step 1 : nav to mission_point 
  while (!mission_type_)
  {
    sleep(0.2);         //
  }
  std_msgs::Int8 car_msg;
  car_msg.data = 1;     // ready
  pub_.publish(car_msg);// 发布ready的话题 内容1
  ROS_INFO("Sending mission_point");
  mission_point.target_pose.header.stamp = ros::Time::now();
  MBC_ptr_->sendGoal(mission_point);
  
  while (ros::ok())
  {
    MBC_ptr_->waitForResult();
    if(MBC_ptr_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
      if_arrived_mission_point_ = true;
      ROS_INFO("car arrived mission_point.");
      std_msgs::Int8 launch_msg;
      launch_msg.data = 2;
      pub_.publish(launch_msg);// 发布到达任务点的话题 内容2
      break;
    }
    else{
      ROS_INFO("The car failed to move to mission_point.");
      //error loop todo
    }
  }
  //step 2 : wait for mission
  // while (ros::ok())
  // {
  //   if (mission_type_ == 0)
  //   {
  //     ROS_INFO("CarRace, Don't get mission.Check per second.");
  //   }
  //   else if (mission_type_ >= 1 && mission_type_ <= 4)
  //   {
  //     ROS_INFO("CarRace, Get mission [%d]",mission_type_);
  //     break;
  //   }
  //   else
  //   {
  //     ROS_INFO("CarRace, Get error mission [%d]",mission_type_);
  //   }
  //   sleep(1.0);
  // }
  //step 3 : nav to classification_point 
  ROS_INFO("Sending classification_point");
  classification_point.target_pose.header.stamp = ros::Time::now();
  MBC_ptr_->sendGoal(classification_point);
  while (ros::ok())
  {
    MBC_ptr_->waitForResult();
    if(MBC_ptr_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
      if_arrived_classification_point_ = true;
      ROS_INFO("car arrived classification_point.");
      break;
    }
    else{
      ROS_INFO("The car failed to move to classification_point.");
      //error loop todo
    }
  }

  //step 4 : appouch to arm 
  std_srvs::Trigger appouch_srv;
  while (ros::ok())
  {
    if (!approach_client_.call(appouch_srv)){
      ROS_INFO("Can't find marker.");
      sleep(1.0);
      //todo
    }
    else{
      //appouch_srv.request.is_load_state = true;
      if (appouch_srv.response.success)
      {
        ROS_INFO("Appouched.");
        std_msgs::Int8 Appouched_msg;
        Appouched_msg.data = 3;
        pub_.publish(Appouched_msg);// 发布已经靠近机械臂的话题信息，内容 3，等待机械臂投递
        break;
      }
      else
      {
        //todo
      }
    }
    //todo
  }

  //step 5 : wait for arm finish
  while (ros::ok())
  {
    if (if_arm_finished_ == false)
    {
      ROS_INFO("CarRace, Waiting for arm .Check per second.");
      sleep(1.0);
    }
    else
    {
      ROS_INFO("CarRace, Arm finish do next.");
      break;
    }
    
  }
  //step 6 : nav to  end_point 
  ROS_INFO("Sending end_point");
  end_point.target_pose.header.stamp = ros::Time::now();
  MBC_ptr_->sendGoal(end_point);
  while (ros::ok())
  {
    MBC_ptr_->waitForResult();
    if(MBC_ptr_->getState() == actionlib::SimpleClientGoalState::SUCCEEDED){
      ROS_INFO("car arrived end_point[%d].",mission_type_);
      break;
    }
    else{
      ROS_INFO("The car failed to move to end_point.");
      //error loop todo
    }
  }
  std_msgs::Int8 finish_msg;
  finish_msg.data = 4;
  pub_.publish(finish_msg);// 发布已经完成所有任务，内容4
}


int main(int argc, char** argv){
  ros::init(argc, argv, "CarRace_node");
  CarRace cc;
  return 0;
}
