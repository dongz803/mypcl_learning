#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/search/kdtree.h>
#include <pcl/surface/mls.h>
#include <iostream>
#include <string>
#include <cstdio>

int main(int argc, char** argv)
{
  if (argc < 2)
  {
    std::cout << "Usage:" << std::endl;
    std::cout << "  rosrun pcl_surface resampling <input.pcd> [search_radius]" << std::endl;
    std::cout << std::endl;
    std::cout << "Example:" << std::endl;
    std::cout << "  rosrun pcl_surface resampling /home/user/my_pcl/src/pcl_surface/ism_train_cat.pcd" << std::endl;
    std::cout << "  rosrun pcl_surface resampling /home/user/my_pcl/src/pcl_surface/ism_train_cat.pcd 2.5" << std::endl;
    return -1;
  }

  std::string input_file = argv[1];
  double search_radius = 2.5;

  if (argc >= 3)
  {
    try
    {
      search_radius = std::stod(argv[2]);
    }
    catch (...)
    {
      std::cerr << "Invalid search_radius: " << argv[2] << std::endl;
      return -1;
    }
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());

  if (pcl::io::loadPCDFile<pcl::PointXYZ>(input_file, *cloud) == -1)
  {
    std::cerr << "Failed to load PCD file: " << input_file << std::endl;
    return -1;
  }

  std::cout << "Loaded file: " << input_file << std::endl;
  std::cout << "Input points: " << cloud->size() << std::endl;

  if (cloud->empty())
  {
    std::cerr << "Input cloud has no data." << std::endl;
    return -1;
  }

  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  pcl::PointCloud<pcl::PointNormal>::Ptr mls_points(new pcl::PointCloud<pcl::PointNormal>);

  pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointNormal> mls;
  mls.setInputCloud(cloud);
  mls.setSearchMethod(tree);
  mls.setSearchRadius(search_radius);
  mls.setPolynomialOrder(2);
  mls.setComputeNormals(true);
  mls.setSqrGaussParam(search_radius * search_radius);

  std::cout << "MLS search radius: " << search_radius << std::endl;

  mls.process(*mls_points);

  std::cout << "Output points: " << mls_points->size() << std::endl;

  if (mls_points->empty())
  {
    std::cerr << "MLS output cloud is empty." << std::endl;
    return -1;
  }

  char buf[64];
  std::snprintf(buf, sizeof(buf), "mls_r_%.2f.pcd", search_radius);
  std::string output_file = buf;

  if (pcl::io::savePCDFileASCII(output_file, *mls_points) == -1)
  {
    std::cerr << "Failed to save output file: " << output_file << std::endl;
    return -1;
  }

  std::cout << "Saved output file: " << output_file << std::endl;
  return 0;
}
