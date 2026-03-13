import rospy


from sensor_msgs.msg import Image

image_pub = rospy.Publisher("image_topic_car",Image,1)

image_temp=Image()
header = Header(stamp=rospy.Time.now())
header.frame_id = 'map'
image_temp.height= 448   
image_temp.width = 448
image_temp.encoding='rgb8'

image_temp.data=np.array(imgdata).tostring()
#print(imgdata)
#image_temp.is_bigendian=True
image_temp.header=header
image_temp.step=448*448*3
image_pub.publish(image_temp)
