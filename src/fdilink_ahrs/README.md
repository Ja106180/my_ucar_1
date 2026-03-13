## fdilink的imu驱动包

### 使用：    
ahrs_driver.launch
```
<launch>
  <node pkg="fdilink_ahrs" name="ahrs_driver" type="ahrs_driver" output="screen" >
    <param name="debug"  value="false"/>           # 是否打印debug的数据
    <param name="port"  value="/dev/ttyTHS1"/>     # 端口：晓板载imu默认为ttyTHS1,无需修改。
    <param name="imu_topic"  value="/imu"/>        # imu的topic_name
    <param name="imu_frame"  value="imu"/>         # imu的frame_id
  </node>
</launch> 

```
调用的ahrs_driver节点仅会发布`sensor_msgs/Imu`格式的imu topic。
```
std_msgs/Header header
  uint32 seq
  time stamp
  string frame_id
geometry_msgs/Quaternion orientation
  float64 x
  float64 y
  float64 z
  float64 w
float64[9] orientation_covariance
geometry_msgs/Vector3 angular_velocity
  float64 x
  float64 y
  float64 z
float64[9] angular_velocity_covariance
geometry_msgs/Vector3 linear_acceleration
  float64 x
  float64 y
  float64 z
float64[9] linear_acceleration_covariance
```

### 已知问题：
#### 20200402
1.周期性丢帧
    收到地面站第一帧数据前一帧的0x41的sn值比前一帧+3（即丢两帧），
    收到地面站第一帧数据sn值也有丢失
    收到地面站第二帧数据后一帧的sn值也有丢失。
    综上表现为sn lost 连续三次出现，不过不影响imu数据发布。待与爱迪方面沟通解决（优先级应该比较低）
2.多次关闭后只能读到0xff。（晓上没有复现出来。）