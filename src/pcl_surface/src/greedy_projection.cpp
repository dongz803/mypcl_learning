#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/vtk_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/features/normal_3d.h>
#include <pcl/surface/gp3.h>
#include <pcl/conversions.h>

#include <iostream>
#include <string>
#include <cstdio>

int main(int argc, char** argv)
{
  if (argc < 2)
  {
    std::cout << "Usage:" << std::endl;
    std::cout << "  rosrun pcl_surface greedy_projection <input.pcd> [search_radius]" << std::endl;
    std::cout << std::endl;
    std::cout << "Example:" << std::endl;
    std::cout << "  rosrun pcl_surface greedy_projection /home/user/my_pcl/bun0.pcd" << std::endl;
    std::cout << "  rosrun pcl_surface greedy_projection /home/user/my_pcl/bun0.pcd 2.5" << std::endl;
    return -1;
  }

  std::string input_file = argv[1];
  double search_radius = 2.5;   // 默认值，和你前面 MLS 调参思路保持一致，便于先跑通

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

  // 读取输入点云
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

  // 法线估计
  pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> n;
  pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());

  tree->setInputCloud(cloud);
  n.setInputCloud(cloud);
  n.setSearchMethod(tree);
  n.setKSearch(20);
  n.compute(*normals);

  if (normals->empty())
  {
    std::cerr << "Normal estimation failed: normals are empty." << std::endl;
    return -1;
  }

  std::cout << "Computed normals: " << normals->size() << std::endl;

  // 拼接点和法线
  pcl::PointCloud<pcl::PointNormal>::Ptr cloud_with_normals(new pcl::PointCloud<pcl::PointNormal>());
  pcl::concatenateFields(*cloud, *normals, *cloud_with_normals);

  if (cloud_with_normals->empty())
  {
    std::cerr << "PointNormal cloud is empty." << std::endl;
    return -1;
  }

  // 为三角化创建搜索树
  pcl::search::KdTree<pcl::PointNormal>::Ptr tree2(new pcl::search::KdTree<pcl::PointNormal>());
  tree2->setInputCloud(cloud_with_normals);

  // 贪婪投影三角化
  pcl::GreedyProjectionTriangulation<pcl::PointNormal> gp3;
  pcl::PolygonMesh triangles;

  gp3.setSearchRadius(search_radius);
  gp3.setMu(2.5);
  gp3.setMaximumNearestNeighbors(100);
  gp3.setMaximumSurfaceAngle(M_PI / 4.0);
  gp3.setMinimumAngle(M_PI / 18.0);
  gp3.setMaximumAngle(2.0 * M_PI / 3.0);
  gp3.setNormalConsistency(false);

  gp3.setInputCloud(cloud_with_normals);
  gp3.setSearchMethod(tree2);

  std::cout << "Greedy Projection search radius: " << search_radius << std::endl;

  gp3.reconstruct(triangles);

  std::cout << "Reconstructed polygons: " << triangles.polygons.size() << std::endl;
  std::cout << "Mesh cloud data size: " << triangles.cloud.width * triangles.cloud.height << std::endl;

  if (triangles.polygons.empty())
  {
    std::cerr << "Mesh reconstruction failed: no polygons generated." << std::endl;
    std::cerr << "Try increasing search_radius, e.g. 3.0 or 5.0." << std::endl;
    return -1;
  }

  // 获取附加信息（可选）
  std::vector<int> parts = gp3.getPartIDs();
  std::vector<int> states = gp3.getPointStates();

  std::cout << "Part IDs count: " << parts.size() << std::endl;
  std::cout << "Point states count: " << states.size() << std::endl;

  // 保存输出网格
  char buf[128];
  std::snprintf(buf, sizeof(buf), "greedy_mesh_r_%.2f.vtk", search_radius);
  std::string output_file = buf;

  if (pcl::io::saveVTKFile(output_file, triangles) == -1)
  {
    std::cerr << "Failed to save mesh file: " << output_file << std::endl;
    return -1;
  }

  std::cout << "Saved mesh file: " << output_file << std::endl;
  return 0;
}
