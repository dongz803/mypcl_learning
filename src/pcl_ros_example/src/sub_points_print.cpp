#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

class SubPrint {
public:
  SubPrint(ros::NodeHandle& nh) {
    std::string topic;
    nh.param<std::string>("topic", topic, "/camera/depth/color/points");
    sub_ = nh.subscribe(topic, 1, &SubPrint::cb, this);
    ROS_INFO_STREAM("Subscribing: " << topic);
  }

  void cb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);
    ROS_INFO_STREAM_THROTTLE(1.0, "points=" << cloud.size()
      << " frame=" << msg->header.frame_id);
  }

private:
  ros::Subscriber sub_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "camera/depth/color/points");
  ros::NodeHandle nh("~");
  SubPrint node(nh);
  ros::spin();
  return 0;
}
