# 代码结构 
## fkie——浙大通信软件
负责集群间话题通信
## script——脚本文件夹
负责启动第三方功能：
1. fkie.sh负责启动fkie
## ZL——无人车算法功能
### 1. core——自主算法功能包
1. api_zl——外部启动launch集合
	1.  detection.launch——目标识别
	2.  explore.launch——单车探索
	3.  formation_1.launch——编队头车
	4.  formation_x.launch（x=2、3、...）——编队跟随车
	5.  location.launch——定位算法
	6.  p2p.launch——单车自主
	7.  person_follow.launch——目标跟踪
2. cmu_explore——探索功能包
3. local_planner_cy——编队规划算法
4. local_planner_zl——单车规划算法
5. passable_area_analysis——基于雷达点云的可通行区域分析
6. path_follower_zl——单车控制算法
### 2. downstream——底盘控制包
### 3. upstream——传感器包
1. cam——相机功能包
2. lidar——雷达功能包
### 4. util——插件包
1. common_private_msgs——自定义消息包
2. config_pkg_zl——rviz配置文件包
3. formation_type_plugin——编队rviz插件
4. waypoint_rviz_plugin——单车目标点rviz插件
