import paramiko

# 远程主机的连接信息
hostname = '192.168.1.65'
port = 22
username = 'orin'
password = '123456'

# 创建SSH客户端
client = paramiko.SSHClient()
client.set_missing_host_key_policy(paramiko.AutoAddPolicy())

try:
    # 连接到远程主机
    client.connect(hostname, port, username, password)
    
    # 启动 roscore 的 screen 命令，确保是交互式 shell，并加载 ROS 环境
    roscore_command = "screen -dmS roscore bash -ic 'source /opt/ros/noetic/setup.bash && roscore'"
    stdin, stdout, stderr = client.exec_command(roscore_command)
    print("ROScore Command Output:")
    print(stdout.read().decode())
    print("ROScore Command Error:")
    print(stderr.read().decode())
    
    # 启动 fkie_master_discovery 的 screen 命令，确保是交互式 shell，并加载 ROS 环境
    discovery_command = "screen -dmS discovery bash -ic 'source /opt/ros/noetic/setup.bash && source ~/zju/devel/setup.bash && rosrun fkie_master_discovery master_discovery'"
    stdin, stdout, stderr = client.exec_command(discovery_command)
    print("Discovery Command Output:")
    print(stdout.read().decode())
    print("Discovery Command Error:")
    print(stderr.read().decode())
    
    print("Commands are running in detached screen sessions.")
    
finally:
    # 关闭SSH连接
    client.close()
