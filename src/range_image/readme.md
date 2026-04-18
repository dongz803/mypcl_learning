该文件夹为pcl中深度图像部分

- range_image_creation.cpp:代码功能为根据点云数据生成深度图像，结果如下：

><img src="/home/user/.config/Typora/typora-user-images/image-20260309140453664.png" alt="image-20260309140453664" style="zoom: 50%;" />

-  range_image_border_extraction.cpp:代码功能为从深度图像提取边界。需要说明的是这里使用的并非官方的pcl::RangeImageBorderExtractor border_extractor(&range_image);库，因为运行的时候这里内部会崩溃，可能和所使用的pcd有关大概率是因为数组越界。于是这里使用的方法是法向量+曲率阈值提取边缘的方法，效果如下：

><img src="/home/user/.config/Typora/typora-user-images/image-20260309141117419.png" alt="image-20260309141117419" style="zoom: 25%;" />

曲面三维重建：
