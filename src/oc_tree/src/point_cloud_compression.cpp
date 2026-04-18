// point_cloud_compression.cpp  (single-node: compress + decompress + publish)
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <pcl/compression/octree_pointcloud_compression.h>

#include <sstream>
#include <string>
#include <vector>
#include <memory>
#include <chrono>

class RealtimeCompressDecompress
{
public:
  RealtimeCompressDecompress()
  : nh_(), pnh_("~"), use_color_(true)
  {
    // -------- params --------
    pnh_.param<std::string>("input_topic", input_topic_, "/camera/depth/color/points");
    pnh_.param<std::string>("decompressed_topic", decompressed_topic_, "/decompressed_points");
    pnh_.param<bool>("use_color", use_color_, true);

    // profile 字符串（可用 LOW/MED/HIGH + WITH/WITHOUT_COLOR）
    pnh_.param<std::string>("compression_profile", profile_str_,
                            std::string("MED_RES_ONLINE_COMPRESSION_WITH_COLOR"));

    profile_ = parseProfile(profile_str_, use_color_);

    // 固定 frame（默认沿用输入 msg 的 frame_id；如果你想强制某个 frame，可以 param 传）
    pnh_.param<bool>("use_input_frame", use_input_frame_, true);
    pnh_.param<std::string>("fixed_frame_id", fixed_frame_id_, std::string("camera_link"));

    // -------- pubs/subs --------
    pub_decompressed_ = nh_.advertise<sensor_msgs::PointCloud2>(decompressed_topic_, 1);
    sub_ = nh_.subscribe(input_topic_, 1, &RealtimeCompressDecompress::cb, this);

    // -------- compressor/decoder --------
    bool show_stats = false;

    if (use_color_)
    {
      encoder_color_ = std::make_shared<pcl::io::OctreePointCloudCompression<pcl::PointXYZRGBA>>(
          profile_, show_stats);
      decoder_color_ = std::make_shared<pcl::io::OctreePointCloudCompression<pcl::PointXYZRGBA>>(
          profile_, show_stats);
      ROS_INFO_STREAM("Init COLOR codec, profile=" << profile_str_);
    }
    else
    {
      encoder_xyz_ = std::make_shared<pcl::io::OctreePointCloudCompression<pcl::PointXYZ>>(
          profile_, show_stats);
      decoder_xyz_ = std::make_shared<pcl::io::OctreePointCloudCompression<pcl::PointXYZ>>(
          profile_, show_stats);
      ROS_INFO_STREAM("Init XYZ codec, profile=" << profile_str_);
    }

    ROS_INFO_STREAM("Subscribing: " << input_topic_);
    ROS_INFO_STREAM("Publishing : " << decompressed_topic_);
  }

private:
  static pcl::io::compression_Profiles_e parseProfile(const std::string& s, bool use_color)
  {
    if (use_color)
    {
      if (s == "LOW_RES_ONLINE_COMPRESSION_WITH_COLOR")  return pcl::io::LOW_RES_ONLINE_COMPRESSION_WITH_COLOR;
      if (s == "MED_RES_ONLINE_COMPRESSION_WITH_COLOR")  return pcl::io::MED_RES_ONLINE_COMPRESSION_WITH_COLOR;
      if (s == "HIGH_RES_ONLINE_COMPRESSION_WITH_COLOR") return pcl::io::HIGH_RES_ONLINE_COMPRESSION_WITH_COLOR;
      // 容错：用户传了 without_color，但仍选择 color
      if (s == "LOW_RES_ONLINE_COMPRESSION_WITHOUT_COLOR")  return pcl::io::LOW_RES_ONLINE_COMPRESSION_WITH_COLOR;
      if (s == "MED_RES_ONLINE_COMPRESSION_WITHOUT_COLOR")  return pcl::io::MED_RES_ONLINE_COMPRESSION_WITH_COLOR;
      if (s == "HIGH_RES_ONLINE_COMPRESSION_WITHOUT_COLOR") return pcl::io::HIGH_RES_ONLINE_COMPRESSION_WITH_COLOR;
      return pcl::io::MED_RES_ONLINE_COMPRESSION_WITH_COLOR;
    }
    else
    {
      if (s == "LOW_RES_ONLINE_COMPRESSION_WITHOUT_COLOR")  return pcl::io::LOW_RES_ONLINE_COMPRESSION_WITHOUT_COLOR;
      if (s == "MED_RES_ONLINE_COMPRESSION_WITHOUT_COLOR")  return pcl::io::MED_RES_ONLINE_COMPRESSION_WITHOUT_COLOR;
      if (s == "HIGH_RES_ONLINE_COMPRESSION_WITHOUT_COLOR") return pcl::io::HIGH_RES_ONLINE_COMPRESSION_WITHOUT_COLOR;
      // 容错：用户传了 with_color，但不想用 color
      if (s == "LOW_RES_ONLINE_COMPRESSION_WITH_COLOR")  return pcl::io::LOW_RES_ONLINE_COMPRESSION_WITHOUT_COLOR;
      if (s == "MED_RES_ONLINE_COMPRESSION_WITH_COLOR")  return pcl::io::MED_RES_ONLINE_COMPRESSION_WITHOUT_COLOR;
      if (s == "HIGH_RES_ONLINE_COMPRESSION_WITH_COLOR") return pcl::io::HIGH_RES_ONLINE_COMPRESSION_WITHOUT_COLOR;
      return pcl::io::MED_RES_ONLINE_COMPRESSION_WITHOUT_COLOR;
    }
  }

  void cb(const sensor_msgs::PointCloud2ConstPtr& msg)
  {
    // 统计耗时
    auto t0 = std::chrono::steady_clock::now();

    if (use_color_)
    {
      // 1) ROS -> PCL
      pcl::PointCloud<pcl::PointXYZRGBA>::Ptr raw(new pcl::PointCloud<pcl::PointXYZRGBA>());
      pcl::fromROSMsg(*msg, *raw);
      if (raw->empty()) return;

      // 2) 过滤 NaN/Inf
      pcl::PointCloud<pcl::PointXYZRGBA>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGBA>());
      std::vector<int> idx;
      pcl::removeNaNFromPointCloud(*raw, *cloud, idx);
      if (cloud->empty()) return;

      // alpha 保险
      for (auto &p : cloud->points) p.a = 255;

      // 3) compress
      std::stringstream compressed(std::ios::in | std::ios::out | std::ios::binary);
      encoder_color_->encodePointCloud(cloud, compressed);

      auto t1 = std::chrono::steady_clock::now();

      // 4) decompress
      compressed.seekg(0);
      pcl::PointCloud<pcl::PointXYZRGBA>::Ptr decoded(new pcl::PointCloud<pcl::PointXYZRGBA>());
      decoder_color_->decodePointCloud(compressed, decoded);

      auto t2 = std::chrono::steady_clock::now();

      // 5) publish decompressed as PointCloud2
      sensor_msgs::PointCloud2 out;
      pcl::toROSMsg(*decoded, out);
      out.header.stamp = msg->header.stamp;
      out.header.frame_id = use_input_frame_ ? msg->header.frame_id : fixed_frame_id_;
      pub_decompressed_.publish(out);

      // 6) log
      const std::size_t compressed_bytes = compressed.str().size();
      const double enc_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      const double dec_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();

      ROS_INFO_STREAM_THROTTLE(
          1.0,
          "raw_pts=" << raw->size()
          << ", valid_pts=" << cloud->size()
          << ", decoded_pts=" << decoded->size()
          << ", compressed=" << compressed_bytes << " bytes"
          << ", enc_ms=" << enc_ms
          << ", dec_ms=" << dec_ms
      );
    }
    else
    {
      pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::fromROSMsg(*msg, *raw);
      if (raw->empty()) return;

      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
      std::vector<int> idx;
      pcl::removeNaNFromPointCloud(*raw, *cloud, idx);
      if (cloud->empty()) return;

      std::stringstream compressed(std::ios::in | std::ios::out | std::ios::binary);
      encoder_xyz_->encodePointCloud(cloud, compressed);

      auto t1 = std::chrono::steady_clock::now();

      compressed.seekg(0);
      pcl::PointCloud<pcl::PointXYZ>::Ptr decoded(new pcl::PointCloud<pcl::PointXYZ>());
      decoder_xyz_->decodePointCloud(compressed, decoded);

      auto t2 = std::chrono::steady_clock::now();

      sensor_msgs::PointCloud2 out;
      pcl::toROSMsg(*decoded, out);
      out.header.stamp = msg->header.stamp;
      out.header.frame_id = use_input_frame_ ? msg->header.frame_id : fixed_frame_id_;
      pub_decompressed_.publish(out);

      const std::size_t compressed_bytes = compressed.str().size();
      const double enc_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      const double dec_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();

      ROS_INFO_STREAM_THROTTLE(
          1.0,
          "raw_pts=" << raw->size()
          << ", valid_pts=" << cloud->size()
          << ", decoded_pts=" << decoded->size()
          << ", compressed=" << compressed_bytes << " bytes"
          << ", enc_ms=" << enc_ms
          << ", dec_ms=" << dec_ms
      );
    }
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber sub_;
  ros::Publisher pub_decompressed_;

  std::string input_topic_;
  std::string decompressed_topic_;
  bool use_color_;

  std::string profile_str_;
  pcl::io::compression_Profiles_e profile_;

  bool use_input_frame_;
  std::string fixed_frame_id_;

  std::shared_ptr<pcl::io::OctreePointCloudCompression<pcl::PointXYZRGBA>> encoder_color_;
  std::shared_ptr<pcl::io::OctreePointCloudCompression<pcl::PointXYZRGBA>> decoder_color_;
  std::shared_ptr<pcl::io::OctreePointCloudCompression<pcl::PointXYZ>> encoder_xyz_;
  std::shared_ptr<pcl::io::OctreePointCloudCompression<pcl::PointXYZ>> decoder_xyz_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "point_cloud_codec_realtime");
  RealtimeCompressDecompress node;
  ros::spin();
  return 0;
}
