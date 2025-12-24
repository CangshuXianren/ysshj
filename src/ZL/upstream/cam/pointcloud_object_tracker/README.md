# Record
核心代码在pointcloud_object_tracker.cpp中
## 1.PointcloudObjectTracker::objectOdomRecoverFromVisual
从2D检测框恢复3D点云物体的位姿，通过预设人体宽度，将2D检测框宽度与人体宽度比较来恢复目标的深度信息。(可优化)
维护检测目标各个坐标系下坐标以及和robot的连线方向向量(视野朝向)，发布世界坐标系下坐标
## 2.PointcloudObjectTracker::objectTrackingFromPC
calculateSearchBox1()根据目标检测坐标和cube的先验信息确定点云搜索框；isInConvex()筛选出搜索框内的点云，放入point_cloud_in_bbox维护；
对聚类点云取平均值获得聚类中心点current_car_p；
根据聚类中心点计算检测框calculateSearchBox2()；isInConvex()筛选出聚类后搜索框内的点云，放入point_cloud_in_bbox2维护；发布聚类物体点云和除去聚类物体后的点云；
进行ekf跟踪，并发布ekf恢复后的目标odom；
## 需要订阅的关键话题
fast_lio发布的点云话题："/cloud_registered"
自车定位话题："/ekf/ekf_odom"
2D目标检测话题："/yolov8/detections"
云台与动捕话题不需要
## tf关系待更改
目前rvir里坐标系为右手坐标系，此处直接订阅的原始点云数据与定位数据
## 关于深度信息提取改进思路
用2d检测宽度和长度恢复初步的深度信息，通过点云聚类结果优化深度信息，由优化结果进行重新聚类提取