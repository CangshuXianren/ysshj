roscore
sudo route add -net 224.0.0.0 netmask 224.0.0.0 wlan0 
sudo route add -net 224.0.0.0 netmask 224.0.0.0 eth0 
sleep 1
rosrun fkie_master_discovery master_discovery
sleep 1
roslaunch fkie_master_sync demo_master_sync.launch