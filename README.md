1.若要使用EKF进行传感器融合,需要做如下更改:

*  修改imu话题名称为imu_data话题，并改变四元数中w为其相反数；
*  修改tf_server中，camera、laser、imu的父link为/base_footprint，且其base_footprint->imu中欧拉角rpy均设置为0,见tf_server.launch
*  发布两个静态tf，map->odom与map->odom_combined，见tf_server.launch。
*  增加path显示节点”by_path”用于将位置和姿态以nav_msgs/path的形式发布出来，便于rviz中“path”插件订阅。
*  robot_pose_ekf中设置“vo_used”为“false”；

2 启动方式
创建启动文件,用于启动小车base_driver，imu发布节点、静态tf发布节点、ekf节点与轨迹查看节点。见robot_pose_ekf功能包中ekf_test_io.launch。

```
<launch>
<include file="$(find ucar_controller)/launch/base_driver.launch"/>  
<include file="$(find ucar_controller)/launch/tf_server.launch"/> 
<include file="$(find fdilink_ahrs)/launch/ahrs_driver.launch"/>

<node pkg="robot_pose_ekf" type="robot_pose_ekf" name="robot_pose_ekf">
  <param name="output_frame" value="odom_combined"/>
  <param name="base_footprint_frame" value="base_footprint"/>
  <param name="freq" value="30.0"/>
  <param name="sensor_timeout" value="1.0"/>  
  <param name="odom_used" value="true"/>
  <param name="imu_used" value="true"/>
  <param name="vo_used" value="false"/>

</node>
  
<node pkg="show_trajectory" type="by_path" name="by_path">
</node>
</launch>
```




