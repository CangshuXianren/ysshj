#!/bin/bash
# 创建公钥
if [ -f "$HOME/.ssh/id_rsa.pub" ]; then
    echo "$HOME/.ssh/id_rsa.pub exists"
else
    echo "create pub key"
    ssh-keygen -m PEM -t rsa
fi

user='yabo'

##############################################################
# 设置host ip地址和name的对应关系
# 为每一个host，生成需要存入该/etc/hosts文件中的内容，放在host_info[i]中
##############################################################
host_ips=(192.168.1.162 192.168.1.182 192.168.1.183)
host_name=(robot162 robot182 robot183)

local_host_ip=`ifconfig -a|grep inet|grep -v 127.0.0.1|grep -v inet6|awk '{print $2}'|tr -d "addr:"​`
locat_host_name=`hostname`

echo -e "local host ip is : ${local_host_ip} \nlocal host name is : ${locat_host_name}"

host_info_for_local=''

for i in "${!host_ips[@]}";
do
    str[i]="${host_ips[i]}  ${host_name[i]}"
    host_info_for_local+="${str[i]}\n"
done

# 修改本地的/etc/hosts，把远程的ip和hostname都加进来
printf "$host_info_for_local" | sudo tee -a /etc/hosts > /dev/null


for i in "${!host_ips[@]}";
do
    host_info[i]="${local_host_ip}  ${locat_host_name} \n"
    for j in "${!host_ips[@]}";
    do
        # host本身自己的不添加，只添加他人的
        if [ $i -ne $j ]; then 
            host_info[i]+="${str[j]} \n"
        fi
    done
done

for i in "${!host_ips[@]}";
do
    echo -e ${host_info[i]}
done



##############################################################
# 打包
rm -rf $HOME/catkin_ws.tar
tar -czvhf $HOME/catkin_ws.tar -C $HOME/catkin_ws src

##############################################################
for i in "${!host_ips[@]}";
do
    echo "---------------------------"
    host=${host_ips[i]}
    hostname=${host_name[i]}

    # 添加公钥
    echo "1. Add public key to the host ${host}."
    cat $HOME/.ssh/id_rsa.pub | ssh ${user}@${host} 'cat >> .ssh/authorized_keys'
    
    # 修改hostname，需要sudo权限
    #ip地址分割到ADDR数组中
    IFS='.' read -ra ADDR <<< "${host}"
    # hostname="robot${ADDR[3]}"

    echo "2. Change the hostname of ${host} to ${hostname}"
    ssh -t ${user}@${host} "sudo hostnamectl set-hostname ${hostname}"
    
    # 修改hosts
    echo "3. Add the hostname and host to /etc/hosts"
    ssh -t ${user}@${host} "printf \"${host_info[i]}\" | sudo tee -a /etc/hosts > /dev/null"
    
    # 拷贝文件
    echo "4. Copy the file to the host ${host}"
    ssh ${user}@${host} 'rm -rf ~/catkin_ws ~/catkin_ws.tar && mkdir ~/catkin_ws'
    scp -C -p -r $HOME/catkin_ws.tar ${user}@${host}:~/
    ssh ${user}@${host} 'tar xf ~/catkin_ws.tar -C ~/catkin_ws'
    ssh ${user}@${host} 'cd ~/catkin_ws && catkin build'
    echo "source ~/catkin_ws/devel/setup.sh" | ssh ${user}@${host} 'cat >> ~/.bashrc'

    # 设置自动启动
    echo "5. Set the service to start automatically"
    # install  ros-noetic-robot-upstart first
    ssh -t ${user}@${host} 'rosrun robot_upstart install fkie_node_manager/launch/base.launch --job myrobot'
    # 删除可以用命令 rosrun robot_upstart uninstall myrobot 
    ssh -t ${user}@${host} 'sudo systemctl daemon-reload && sudo systemctl start myrobot'
    #也可以通过sudo service myrobot start命令手动启动
done