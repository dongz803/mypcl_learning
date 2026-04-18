#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <pcl/range_image/range_image.h>
#include <pcl/features/range_image_border_extractor.h>

#include <Eigen/Geometry>
#include <limits>
#include <string>

#include <pcl/features/normal_3d.h>
#include <pcl/search/kdtree.h>
#include <pcl/io/pcd_io.h>


class RangeImageBorderExtractionROS
{
public:
  using PointType = pcl::PointXYZ;
  using RangePointType = pcl::PointWithRange;

  RangeImageBorderExtractionROS(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  {
    pnh.param<std::string>("input_topic", input_topic_, std::string("/points"));
    pnh.param<std::string>("frame_id", output_frame_id_, std::string("map"));
    pnh.param<float>("angular_resolution_deg", angular_resolution_deg_, 0.5f);
    pnh.param<int>("coordinate_frame", coordinate_frame_int_, static_cast<int>(pcl::RangeImage::CAMERA_FRAME));
    pnh.param<bool>("set_unseen_to_max_range", set_unseen_to_max_range_, false);
    pnh.param<float>("max_angle_width_deg", max_angle_width_deg_, 360.0f);
    pnh.param<float>("max_angle_height_deg", max_angle_height_deg_, 180.0f);
    pnh.param<float>("noise_level", noise_level_, 0.0f);
    pnh.param<float>("min_range", min_range_, 0.0f);
    pnh.param<int>("border_size", border_size_, 1);

    sub_cloud_ = nh.subscribe(input_topic_, 1, &RangeImageBorderExtractionROS::cloudCallback, this);

    pub_obstacle_ = nh.advertise<sensor_msgs::PointCloud2>("/range_border/obstacle", 1);
    pub_veil_     = nh.advertise<sensor_msgs::PointCloud2>("/range_border/veil", 1);
    pub_shadow_   = nh.advertise<sensor_msgs::PointCloud2>("/range_border/shadow", 1);

    ROS_INFO("RangeImageBorderExtractionROS started.");
    ROS_INFO("Subscribed topic: %s", input_topic_.c_str());
  }

private:
  void saveRangePoints(const pcl::PointCloud<RangePointType>::Ptr& input,
                     const std::string& filename)
{
  pcl::PointCloud<pcl::PointXYZ> output;
  output.reserve(input->size());

  for (const auto& p : input->points)
  {
    if (!pcl::isFinite(p))
      continue;

    output.push_back(pcl::PointXYZ(p.x, p.y, p.z));
  }

  output.width = static_cast<uint32_t>(output.size());
  output.height = 1;
  output.is_dense = false;

  pcl::io::savePCDFileBinary(filename, output);

  ROS_INFO("Saved %zu points to %s",
           output.size(),
           filename.c_str());
}

  // void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
  // {
  //   pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>());
  //   pcl::fromROSMsg(*cloud_msg, *cloud);

  //   if (cloud->empty())
  //   {
  //     ROS_WARN_THROTTLE(2.0, "Input cloud is empty.");
  //     return;
  //   }

  //   // 原始示例里如果读取 PCD，会用 sensor_origin_ 和 sensor_orientation_ 构造 scene_sensor_pose
  //   // 这里 ROS 实时点云通常直接使用点云自身携带的信息；若没有，就默认 Identity
  //   Eigen::Affine3f scene_sensor_pose = Eigen::Affine3f::Identity();

  //   if (!std::isnan(cloud->sensor_origin_.x()) &&
  //       !std::isnan(cloud->sensor_origin_.y()) &&
  //       !std::isnan(cloud->sensor_origin_.z()))
  //   {
  //     scene_sensor_pose =
  //         Eigen::Affine3f(Eigen::Translation3f(
  //             cloud->sensor_origin_[0],
  //             cloud->sensor_origin_[1],
  //             cloud->sensor_origin_[2])) *
  //         Eigen::Affine3f(cloud->sensor_orientation_);
  //   }

  //   const float angular_resolution = pcl::deg2rad(angular_resolution_deg_);
  //   const float max_angle_width = pcl::deg2rad(max_angle_width_deg_);
  //   const float max_angle_height = pcl::deg2rad(max_angle_height_deg_);
  //   const pcl::RangeImage::CoordinateFrame coordinate_frame =
  //       static_cast<pcl::RangeImage::CoordinateFrame>(coordinate_frame_int_);

  //   pcl::RangeImage range_image;
  //   range_image.createFromPointCloud(
  //       *cloud,
  //       angular_resolution,
  //       max_angle_width,
  //       max_angle_height,
  //       scene_sensor_pose,
  //       coordinate_frame,
  //       noise_level_,
  //       min_range_,
  //       border_size_);

  //   if (set_unseen_to_max_range_)
  //   {
  //     range_image.setUnseenToMaxRange();
  //   }

  //   pcl::RangeImageBorderExtractor border_extractor(&range_image);
  //   pcl::PointCloud<pcl::BorderDescription> border_descriptions;
  //   border_extractor.compute(border_descriptions);

  //   pcl::PointCloud<RangePointType>::Ptr obstacle_points(new pcl::PointCloud<RangePointType>());
  //   pcl::PointCloud<RangePointType>::Ptr veil_points(new pcl::PointCloud<RangePointType>());
  //   pcl::PointCloud<RangePointType>::Ptr shadow_points(new pcl::PointCloud<RangePointType>());

  //   for (int y = 0; y < static_cast<int>(range_image.height); ++y)
  //   {
  //     for (int x = 0; x < static_cast<int>(range_image.width); ++x)
  //     {
  //       const int idx = y * range_image.width + x;
  //       const auto& border = border_descriptions[idx];
  //       const auto& pt = range_image[idx];

  //       if (!pcl::isFinite(pt))
  //         continue;

  //       if (border.traits[pcl::BORDER_TRAIT__OBSTACLE_BORDER])
  //         obstacle_points->push_back(pt);

  //       if (border.traits[pcl::BORDER_TRAIT__VEIL_POINT])
  //         veil_points->push_back(pt);

  //       if (border.traits[pcl::BORDER_TRAIT__SHADOW_BORDER])
  //         shadow_points->push_back(pt);
  //     }
  //   }

  //   publishCloud(obstacle_points, cloud_msg->header, pub_obstacle_);
  //   publishCloud(veil_points, cloud_msg->header, pub_veil_);
  //   publishCloud(shadow_points, cloud_msg->header, pub_shadow_);
  // }
//  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
// {
//   pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>());
//   pcl::fromROSMsg(*cloud_msg, *cloud);

//   if (cloud->empty())
//   {
//     ROS_WARN_THROTTLE(2.0, "Input cloud is empty.");
//     return;
//   }

//   pcl::PointCloud<PointType>::Ptr filtered(new pcl::PointCloud<PointType>());
//   filtered->reserve(cloud->size());

//   for (const auto& p : cloud->points)
//   {
//     if (pcl::isFinite(p))
//       filtered->push_back(p);
//   }

//   filtered->width = static_cast<uint32_t>(filtered->size());
//   filtered->height = 1;
//   filtered->is_dense = false;

//   if (filtered->empty())
//   {
//     ROS_WARN("Filtered cloud is empty.");
//     return;
//   }

//   ROS_INFO("Received cloud: raw=%zu filtered=%zu", cloud->size(), filtered->size());

//   // 先固定成 Identity，避免依赖 ROS 消息里不可靠的 sensor pose
//   Eigen::Affine3f scene_sensor_pose = Eigen::Affine3f::Identity();

//   // 先用更保守、更稳定的参数
//   const float angular_resolution = pcl::deg2rad(0.5f);
//   const float max_angle_width = pcl::deg2rad(360.0f);
//   const float max_angle_height = pcl::deg2rad(180.0f);
//   const pcl::RangeImage::CoordinateFrame coordinate_frame = pcl::RangeImage::LASER_FRAME;

//   pcl::RangeImage range_image;
//   range_image.createFromPointCloud(
//       *filtered,
//       angular_resolution,
//       max_angle_width,
//       max_angle_height,
//       scene_sensor_pose,
//       coordinate_frame,
//       0.0f,   // noise_level
//       0.0f,   // min_range
//       0);     // border_size，先用 0 更稳

//   if (set_unseen_to_max_range_)
//   {
//     range_image.setUnseenToMaxRange();
//   }

//   ROS_INFO("range_image created: width=%u height=%u points=%zu",
//            range_image.width, range_image.height, range_image.points.size());

//   if (range_image.width == 0 || range_image.height == 0 || range_image.points.empty())
//   {
//     ROS_WARN("Invalid range image.");
//     return;
//   }

//   pcl::RangeImageBorderExtractor border_extractor(&range_image);
//   pcl::PointCloud<pcl::BorderDescription> border_descriptions;

//   ROS_INFO("Computing borders...");
//   border_extractor.compute(border_descriptions);
//   ROS_INFO("Border computation done. descriptions=%zu", border_descriptions.size());

//   if (border_descriptions.empty())
//   {
//     ROS_WARN("Border descriptions are empty.");
//     return;
//   }

//   pcl::PointCloud<RangePointType>::Ptr obstacle_points(new pcl::PointCloud<RangePointType>());
//   pcl::PointCloud<RangePointType>::Ptr veil_points(new pcl::PointCloud<RangePointType>());
//   pcl::PointCloud<RangePointType>::Ptr shadow_points(new pcl::PointCloud<RangePointType>());
  

//   const int valid_size = std::min<int>(range_image.points.size(), border_descriptions.points.size());

//   for (int idx = 0; idx < valid_size; ++idx)
//   {
//     const auto& border = border_descriptions.points[idx];
//     const auto& pt = range_image.points[idx];

//     if (!pcl::isFinite(pt))
//       continue;

//     if (border.traits[pcl::BORDER_TRAIT__OBSTACLE_BORDER])
//       obstacle_points->push_back(pt);

//     if (border.traits[pcl::BORDER_TRAIT__VEIL_POINT])
//       veil_points->push_back(pt);

//     if (border.traits[pcl::BORDER_TRAIT__SHADOW_BORDER])
//       shadow_points->push_back(pt);
//   }

//   ROS_INFO("obstacle=%zu veil=%zu shadow=%zu",
//            obstacle_points->size(), veil_points->size(), shadow_points->size());

//   publishCloud(obstacle_points, cloud_msg->header, pub_obstacle_);
//   publishCloud(veil_points, cloud_msg->header, pub_veil_);
//   publishCloud(shadow_points, cloud_msg->header, pub_shadow_);
//   saveRangePoints(obstacle_points, "obstacle.pcd");
//   saveRangePoints(veil_points, "veil.pcd");
//   saveRangePoints(shadow_points, "shadow.pcd");
// }
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
{
  pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>());
  pcl::fromROSMsg(*cloud_msg, *cloud);

  if (cloud->empty())
  {
    ROS_WARN("Input cloud is empty.");
    return;
  }

  ROS_INFO("Received cloud with %zu points", cloud->size());

  // 1. 过滤非法点
  pcl::PointCloud<PointType>::Ptr filtered(new pcl::PointCloud<PointType>());
  filtered->reserve(cloud->size());

  for (const auto& p : cloud->points)
  {
    if (pcl::isFinite(p))
      filtered->push_back(p);
  }

  filtered->width = filtered->size();
  filtered->height = 1;
  filtered->is_dense = false;

  ROS_INFO("Filtered cloud size: %zu", filtered->size());

  if (filtered->empty())
    return;

  // 2. 计算法向量
  pcl::NormalEstimation<PointType, pcl::Normal> ne;
  ne.setInputCloud(filtered);

  pcl::search::KdTree<PointType>::Ptr tree(new pcl::search::KdTree<PointType>());
  ne.setSearchMethod(tree);

  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());

  ne.setKSearch(20);
  ne.compute(*normals);

  ROS_INFO("Normals computed.");

  // 3. 根据曲率提取边缘
  pcl::PointCloud<pcl::PointXYZ>::Ptr edge_points(new pcl::PointCloud<pcl::PointXYZ>());
  edge_points->reserve(filtered->size());

  const float curvature_threshold = 0.01f;

  for (size_t i = 0; i < filtered->size() && i < normals->size(); ++i)
  {
    if (!pcl::isFinite(normals->points[i]))
      continue;

    if (normals->points[i].curvature > curvature_threshold)
    {
      const auto& p = filtered->points[i];
      edge_points->push_back(pcl::PointXYZ(p.x, p.y, p.z));
    }
  }

  edge_points->width = edge_points->size();
  edge_points->height = 1;
  edge_points->is_dense = false;

  ROS_INFO("Edge points extracted: %zu", edge_points->size());

  // 4. 保存为 PCD
  // pcl::io::savePCDFileBinary("edge_points.pcd", *edge_points);
  if(!saved_once_)
  {
    pcl::io::savePCDFileBinary("edge_points.pcd", *edge_points);
    saved_once_ = true;
  }
  ROS_INFO("Saved edge_points.pcd");
}

  void publishCloud(const pcl::PointCloud<RangePointType>::Ptr& input,
                    const std_msgs::Header& header,
                    ros::Publisher& pub)
  {
    // PointWithRange 直接转 ROS 不太通用，转成 PointXYZ 方便 RViz 显示
    pcl::PointCloud<pcl::PointXYZ> output;
    output.reserve(input->size());

    for (const auto& p : input->points)
    {
      if (!pcl::isFinite(p))
        continue;

      output.push_back(pcl::PointXYZ(p.x, p.y, p.z));
    }

    output.width = static_cast<uint32_t>(output.size());
    output.height = 1;
    output.is_dense = false;

    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(output, msg);
    msg.header = header;

    if (!output_frame_id_.empty())
      msg.header.frame_id = output_frame_id_;

    pub.publish(msg);
  }

private:
  ros::Subscriber sub_cloud_;
  ros::Publisher pub_obstacle_;
  ros::Publisher pub_veil_;
  ros::Publisher pub_shadow_;

  std::string input_topic_;
  std::string output_frame_id_;

  float angular_resolution_deg_;
  int coordinate_frame_int_;
  bool set_unseen_to_max_range_;
  float max_angle_width_deg_;
  float max_angle_height_deg_;
  float noise_level_;
  float min_range_;
  int border_size_;
  bool saved_once_ = false;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "range_image_border_extraction");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  RangeImageBorderExtractionROS node(nh, pnh);
  ros::spin();
  return 0;
}
