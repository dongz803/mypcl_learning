pcl_io包的功能为点云的输入输出

read_pcl.cpp:读取点云数据，结果如下：

><img src="/home/user/.config/Typora/typora-user-images/image-20260309143722358.png" alt="image-20260309143722358" style="zoom:50%;" />

write_pcl.cpp:向pcd写入点云数据，结果如下：

><img src="/home/user/.config/Typora/typora-user-images/image-20260309143945768.png" alt="image-20260309143945768" style="zoom:50%;" />
>
>可以用pcl_viewer可视化pcd

concatenate_clouds.cpp：连接两个不同的点云为一个点云，分为点云字段连接和点云连接两种情况，结果如下：

>点云字段连接以及点云连接
>
><img src="/home/user/.config/Typora/typora-user-images/image-20260309144540114.png" alt="image-20260309144540114" style="zoom: 25%;" />

merge_pcd.cpp：功能也是点云连接，不过与上面不同的是，这里是将两个已有的pcd，连接起来产生一个新的out.pcd，并且是点云连接，结果如下：

