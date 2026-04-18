oc_tree是与八叉树相关的包

point_cloud_compression.cpp：在ros中实时订阅点云，对点云进行八叉树压缩，然后解压再发布（效果一般），启动前需要先启动realsense2节点

octree_change_detection.cpp：用八叉树比较两帧点云，找出第二帧新增的点，结果如下：

> <img src="/home/user/.config/Typora/typora-user-images/image-20260309153308832.png" alt="image-20260309153308832" style="zoom:33%;" />

octree_search.cpp:在点云上建立八叉树，然后进行三种常见的搜索：

体素搜索VoxlSearch，找到与查询点处于同一体素中的点。

k临近搜索nearesKSearch，找到距离查询点最近的K个点并且打印出距离平方。

半径搜索radiusSearch,找出距离查询点小于指定半径的所有点。

结果如下：

><img src="/home/user/.config/Typora/typora-user-images/image-20260309153836635.png" alt="image-20260309153836635" style="zoom:33%;" />
