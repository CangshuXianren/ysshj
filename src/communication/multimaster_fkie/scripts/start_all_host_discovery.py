import paramiko
from scp import SCPClient
import os
import argparse
import sys


# ANSI escape sequences for colors and formatting
RESET = "\033[0m"         # Reset to default formatting
BOLD = "\033[1m"          # Bold text
GREEN = "\033[92m"        # Green text for success
RED = "\033[91m"          # Red text for error
YELLOW = "\033[93m"       # Yellow text for warning
CYAN = "\033[96m"         # Cyan text for information
MAGENTA = "\033[95m"      # Magenta text (used for displaying host file contents)

# Functions for formatted output
def print_info(message):
    """Prints an informational message in cyan."""
    print(f"{CYAN}[INFO]{RESET} {message}")

def print_success(message):
    """Prints a success message in green."""
    print(f"{GREEN}[SUCCESS]{RESET} {message}")

def print_warning(message):
    """Prints a warning message in yellow."""
    print(f"{YELLOW}[WARNING]{RESET} {message}")

def print_error(message):
    """Prints an error message in red."""
    print(f"{RED}[ERROR]{RESET} {message}")


# 读取主机信息的函数，支持空格或Tab分隔
def read_host_info(file_path):
    hosts = []
    with open(file_path, 'r') as f:
        for line in f:
            if line.strip():  # 忽略空行
                # 使用split()自动处理空格和Tab
                ip, hostname, username, password = line.strip().split()
                hosts.append((ip, hostname, username, password))
    return hosts

# 创建SSH客户端
def create_ssh_client(ip, username, password):
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(ip, username=username, password=password)
    return ssh

def start_cmd(client, name, cmd):
    screen_ls_command = "screen -ls"
    ps_ls_command = "ps -a"


    # 检查命令是否已经启动
    stdin, stdout, stderr = client.exec_command(screen_ls_command)
    if name in stdout.read().decode():
        print_info(f"{name} is already running with screen start.")
    else:
        stdin, stdout, stderr = client.exec_command(ps_ls_command)
        if name in stdout.read().decode():
            print_info(f"{name} is already running with native start.")
        else:
            print_info(f"{name} isn't running. try to start it")
            # 执行启动命令
            stdin, stdout, stderr = client.exec_command(cmd)
            print(f"{name} Command Output:")
            print(stdout.read().decode())
            print(f"{name} Command Error:")
            print(stderr.read().decode())

            # 检查是否启动成功
            stdin, stdout, stderr = client.exec_command(screen_ls_command)
            if name in stdout.read().decode():
                print_success(f"{name} start OK.")
            else:
                print_error(f"{name} start Failed.")


# 主函数
def main(host_info_file):
    # 读取主机信息和文件路径
    hosts = read_host_info(host_info_file)

    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())

    # 遍历每个主机
    for ip, hostname, username, password in hosts:
        print('------------------------------')
        print(f"Connecting to {hostname} ({ip})...")
        try:
            # 连接到远程主机
            client.connect(ip, username=username, password=password, timeout=5)
            network_command = "sudo -S -p '' route add -net 224.0.0.0 netmask 224.0.0.0 eth0"
            stdin, stdout, stderr = client.exec_command(network_command)
            stdin.write(password + "\n")  # Provide the password for sudo
            stdin.flush()
            
            # Capture error output
            error_output = stderr.read().decode().strip()
            if error_output:
                if 'File exists' in error_output or '文件已存在' in error_output:
                    print_success("Network setup successfully.")
                else:
                    print_error(f"Error while changing setup network route: {error_output}")
            else:
                print_success("Network setup successfully.")


            # 启动 roscore 的 screen 命令，确保是交互式 shell，并加载 ROS 环境
            roscore_command = "screen -dmS roscore bash -ic 'source /opt/ros/noetic/setup.bash && roscore'"
            start_cmd(client, 'roscore', roscore_command)
            
            # 启动 fkie_master_discovery 的 screen 命令，确保是交互式 shell，并加载 ROS 环境
            discovery_command = "screen -dmS master_discovery bash -ic 'source /opt/ros/noetic/setup.bash && source ~/zju/devel/setup.bash && rosrun fkie_master_discovery master_discovery'"
            start_cmd(client, 'master_discovery', discovery_command)

            # 启动 node_manager_daemon 的 screen 命令，确保是交互式 shell，并加载 ROS 环境
            node_manager_command = "screen -dmS node_manager_daemon bash -ic 'source /opt/ros/noetic/setup.bash && source ~/zju/devel/setup.bash && rosrun fkie_node_manager_daemon node_manager_daemon'"
            start_cmd(client, 'node_manager_daemon', node_manager_command)

            #print_success("Commands are running in detached screen sessions.")
        
        finally:
            # 关闭SSH连接
            client.close()


if __name__ == "__main__":
    # 设置命令行参数解析
    parser = argparse.ArgumentParser(description='start roscore and discovery on all remote hosts.')
    parser.add_argument('host_info_file', help='Path to the hosts info file (IP,hostname,username,password)')
    
    args = parser.parse_args()
    
    main(args.host_info_file)