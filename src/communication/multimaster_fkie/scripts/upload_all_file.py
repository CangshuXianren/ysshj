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

# 读取压缩包路径和目标路径的函数，并展开波浪号(~)为用户主目录
def read_file_paths(file_path):
    file_paths = []
    with open(file_path, 'r') as f:
        for line in f:
            if line.strip():  # 忽略空行
                src_path, dest_path = line.strip().split(',')
                # 展开本地路径中的波浪号
                src_path = os.path.expanduser(src_path)
                file_paths.append((src_path, dest_path))
    return file_paths

# 创建SSH客户端
def create_ssh_client(ip, username, password):
    ssh = paramiko.SSHClient()
    ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    ssh.connect(ip, username=username, password=password)
    return ssh

# 通过SCP上传文件并解压，允许用户选择是否清空目录
def upload_and_extract(ssh, local_file, remote_path, clear_remote_dir=False):
    try:
        remote_dir = os.path.dirname(remote_path)
        
        if clear_remote_dir:
            # 清空远程目标目录
            print_info(f"Clearing remote directory: {remote_dir}")
            stdin, stdout, stderr = ssh.exec_command(f"rm -rf {remote_dir}/*")
            stdout.channel.recv_exit_status()  # 等待命令执行完毕

        # 建立远程文件
        stdin, stdout, stderr = ssh.exec_command(f"mkdir -p {remote_dir}")
        stdout.channel.recv_exit_status()  # 等待命令执行完毕


        # 使用SCP上传文件
        with SCPClient(ssh.get_transport()) as scp:
            scp.put(local_file, remote_path)

        # 在远程主机上解压缩文件，并确保覆盖现有文件或目录
        stdin, stdout, stderr = ssh.exec_command(f"tar -xzf {remote_path} -C {remote_dir}")
        stdout.channel.recv_exit_status()  # 等待命令执行完毕

        print_info(f"Start catkin build in {remote_dir} ...")

        stdin, stdout, stderr = ssh.exec_command(f"cd {remote_dir}/.. && catkin build")
        stdout.channel.recv_exit_status()  # 等待命令执行完毕

        # 打印执行结果
        print(stdout.read().decode())
        print(stderr.read().decode())
    except Exception as e:
        print_error(f"Error during upload or extraction: {e}")

# 主函数
def main(host_info_file, file_paths_file):
    # 读取主机信息和文件路径
    hosts = read_host_info(host_info_file)
    file_paths = read_file_paths(file_paths_file)

    # 在执行前检查所有本地文件是否存在
    for src_file, dest_path in file_paths:
        if not os.path.exists(src_file):
            print_error(f"Error: Local file '{src_file}' does not exist.")
            sys.exit(1)  # 文件不存在，结束任务

    # 询问用户是否要清空远程目标目录
    #clear_remote_dir = input("Do you want to clear the remote target directories before extraction? (Y/N): ").strip().upper() == 'Y'
    clear_remote_dir = False

    # 遍历每个主机
    for ip, hostname, username, password in hosts:
        print_info(f"Connecting to {hostname} ({ip})...")
        try:
            # 创建SSH连接
            ssh = create_ssh_client(ip, username, password)
            
            # 遍历每个压缩包文件及其目标路径
            for src_file, dest_path in file_paths:
                print_info(f"Uploading {src_file} to {hostname}:{dest_path}")
                upload_and_extract(ssh, src_file, dest_path, clear_remote_dir)
            
            ssh.close()
        except Exception as e:
            print_error(f"Failed to connect to {hostname} ({ip}): {e}")

if __name__ == "__main__":
    # 设置命令行参数解析
    parser = argparse.ArgumentParser(description='Upload and extract tar.gz files to remote hosts.')
    parser.add_argument('host_info_file', help='Path to the hosts info file (IP,hostname,username,password)')
    parser.add_argument('file_paths_file', help='Path to the file paths file (local file path, remote target path)')
    
    args = parser.parse_args()
    
    main(args.host_info_file, args.file_paths_file)
