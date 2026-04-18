#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <pcl/io/pcd_io.h>

#include <atomic>
#include <chrono>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

// --- simple non-blocking keyboard (terminal) ---
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>

class Keyboard {
public:
  Keyboard() { enableNonBlocking(); }
  ~Keyboard() { restore(); }

  int readKey() {
    unsigned char c;
    int n = ::read(STDIN_FILENO, &c, 1);
    if (n == 1) return c;
    return -1;
  }

private:
  termios old_{};
  bool ok_{false};

  void enableNonBlocking() {
    if (!isatty(STDIN_FILENO)) return;

    if (tcgetattr(STDIN_FILENO, &old_) != 0) return;
    termios newt = old_;
    newt.c_lflag &= static_cast<unsigned>(~(ICANON | ECHO));
    if (tcsetattr(STDIN_FILENO, TCSANOW, &newt) != 0) return;

    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags == -1) return;
    if (fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) == -1) return;

    ok_ = true;
  }

  void restore() {
    if (!ok_) return;
    tcsetattr(STDIN_FILENO, TCSANOW, &old_);
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags != -1) fcntl(STDIN_FILENO, F_SETFL, flags & ~O_NONBLOCK);
  }
};

class SaverNode {
public:
  SaverNode() {
    ros::NodeHandle pnh("~");
    pnh.param<std::string>("topic", topic_, std::string("/camera/depth/color/points"));
    pnh.param<std::string>("out_dir", out_dir_, std::string("."));
    pnh.param<std::string>("prefix", prefix_, std::string("frame_"));
    pnh.param<bool>("remove_nan", remove_nan_, true);

    sub_ = nh_.subscribe(topic_, 1, &SaverNode::cb, this);

    ROS_INFO_STREAM("Subscribed topic: " << topic_);
    ROS_INFO_STREAM("Output dir: " << out_dir_);
    ROS_INFO_STREAM("Press 's' to save latest frame, 'q' to quit.");
  }

  void spinWithKeyboard() {
    Keyboard kb;
    ros::Rate r(30);

    while (ros::ok() && !quit_) {
      ros::spinOnce();

      int key = kb.readKey();
      if (key == 's' || key == 'S') {
        request_save_ = true;
      } else if (key == 'q' || key == 'Q') {
        quit_ = true;
        ROS_INFO("Quit requested.");
      }

      if (request_save_) {
        request_save_ = false;
        saveLatest();
      }

      r.sleep();
    }
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber sub_;

  std::string topic_;
  std::string out_dir_;
  std::string prefix_;
  bool remove_nan_{true};

  std::mutex mtx_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr latest_{new pcl::PointCloud<pcl::PointXYZ>};
  bool has_latest_{false};

  std::atomic<bool> request_save_{false};
  std::atomic<bool> quit_{false};
  int index_{0};

  void cb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    // Count NaNs
    size_t nan_count = 0;
    for (const auto& p : cloud.points) {
      if (!pcl::isFinite(p)) nan_count++;
    }

    // Optionally remove NaNs
    pcl::PointCloud<pcl::PointXYZ> cleaned;
    if (remove_nan_) {
      std::vector<int> idx;
      pcl::removeNaNFromPointCloud(cloud, cleaned, idx);
    } else {
      cleaned = cloud;
    }

    {
      std::lock_guard<std::mutex> lk(mtx_);
      *latest_ = cleaned;
      has_latest_ = true;
    }

    ROS_INFO_STREAM_THROTTLE(1.0,
      "Cloud: width=" << cloud.width << " height=" << cloud.height
      << " points=" << cloud.size()
      << " NaN=" << nan_count
      << " | after_clean points=" << cleaned.size()
      << " is_dense=" << (cleaned.is_dense ? "true" : "false"));
  }

  void saveLatest() {
    pcl::PointCloud<pcl::PointXYZ>::Ptr snap(new pcl::PointCloud<pcl::PointXYZ>);
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (!has_latest_) {
        ROS_WARN("No cloud received yet, cannot save.");
        return;
      }
      *snap = *latest_;
    }

    char namebuf[256];
    std::snprintf(namebuf, sizeof(namebuf), "%s%04d.pcd", prefix_.c_str(), index_++);
    std::string path = out_dir_ + "/" + std::string(namebuf);

    int ret = pcl::io::savePCDFileBinary(path, *snap);
    if (ret != 0) {
      ROS_ERROR_STREAM("Failed to save: " << path);
      return;
    }
    ROS_INFO_STREAM("Saved: " << path << " points=" << snap->size());
  }
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "save_pcd_from_d435");
  SaverNode node;
  node.spinWithKeyboard();
  return 0;
}
