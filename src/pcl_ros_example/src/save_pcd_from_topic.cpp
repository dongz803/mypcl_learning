#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

class SaveOnce {
public:
  SaveOnce(ros::NodeHandle& nh) {
    nh.param<std::string>("topic", topic_, "/camera/depth/color/points");
    nh.param<std::string>("out", out_, "camera_points.pcd");
    sub_ = nh.subscribe(topic_, 1, &SaveOnce::cb, this);
    ROS_INFO_STREAM("Waiting one message from: " << topic_);
  }

  void cb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    if (cloud.empty()) {
      ROS_WARN("Cloud empty, skip.");
      return;
    }

    if (pcl::io::savePCDFileBinary(out_, cloud) == -1) {
      ROS_ERROR_STREAM("Failed to write " << out_);
      ros::shutdown();
      return;
    }

    ROS_INFO_STREAM("Saved " << cloud.size() << " points to " << out_);
    ros::shutdown(); // 保存一次就退出
  }

private:
  std::string topic_, out_;
  ros::Subscriber sub_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "save_pcd_from_topic");
  ros::NodeHandle nh("~");
  SaveOnce node(nh);
  ros::spin();
  return 0;
}
