#include <pcl/point_types.h>

#include <pcl/features/vfh.h>                     //VFH特征估计类头文件

...//其他相关操作

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud (new pcl::PointCloud<pcl::PointXYZ>);

  pcl::PointCloud<pcl::Normal>::Ptr normals (new pcl::PointCloud<pcl::Normal> ());

...//打开点云文件估计法线等

//创建VFH估计对象vfh，并把输入数据集cloud和法线normal传递给它

  pcl::VFHEstimation<pcl::PointXYZ, pcl::Normal, pcl::VFHSignature308> vfh;

  vfh.setInputCloud (cloud);

  vfh.setInputNormals (normals);

//如果点云是PointNormal类型，则执行vfh.setInputNormals (cloud);

//创建一个空的kd树对象，并把它传递给FPFH估计对象。

//基于已知的输入数据集，建立kdtree

pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr tree (new pcl::KdTreeFLANN<pcl::PointXYZ> ());

  vfh.setSearchMethod (tree);

//输出数据集

  pcl::PointCloud<pcl::VFHSignature308>::Ptr vfhs (new pcl::PointCloud<pcl::VFHSignature308> ());

//计算特征值

  vfh.compute (*vfhs);

// vfhs->points.size ()的大小应该是1，即vfh描述子是针对全局的特征描述