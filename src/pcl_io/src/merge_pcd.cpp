#include <iostream>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "Usage: merge_pcd <a.pcd> <b.pcd> <out.pcd>\n";
    return 1;
  }

  pcl::PointCloud<pcl::PointXYZ> a, b;
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(argv[1], a) != 0) {
    std::cerr << "Failed to load: " << argv[1] << "\n";
    return 1;
  }
  if (pcl::io::loadPCDFile<pcl::PointXYZ>(argv[2], b) != 0) {
    std::cerr << "Failed to load: " << argv[2] << "\n";
    return 1;
  }

  pcl::PointCloud<pcl::PointXYZ> out = a;
  out += b;
  out.width = out.size();
  out.height = 1;
  out.is_dense = a.is_dense && b.is_dense;

  if (pcl::io::savePCDFileASCII(argv[3], out) != 0) {
    std::cerr << "Failed to save: " << argv[3] << "\n";
    return 1;
  }

  std::cout << "Merged: " << a.size() << " + " << b.size()
            << " = " << out.size() << " -> " << argv[3] << "\n";
  return 0;
}
