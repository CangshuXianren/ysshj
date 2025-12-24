import paramiko
from scp import SCPClient
import os
import argparse
import sys
import time
from datetime import datetime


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

def power_off(client, password):

    poweroff_command = "sudo -S -p '' poweroff"
    stdin, stdout, stderr = client.exec_command(poweroff_command)
    stdin.write(password + "\n")  # Provide the password for sudo
    stdin.flush()

    # Capture error output
    error_output = stderr.read().decode().strip()
    if error_output:
        print(error_output)
        print_error(f"Error while poweroff host.")

    else:
        print_success(f"Poweroff host successfully.")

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
            client.connect(ip, username=username, password=password, timeout=2)
            timestamp = time.time()
            power_off(client,password)
        except Exception as e:
            # Handle SSH connection errors and mark the host as failed
            print_error(f"Failed to connect to host. Error: {str(e)}")
        finally:
            # 关闭SSH连接
            client.close()


if __name__ == "__main__":
    # 设置命令行参数解析
    parser = argparse.ArgumentParser(description='start roscore and discovery on all remote hosts.')
    parser.add_argument('host_info_file', help='Path to the hosts info file (IP,hostname,username,password)')
    
    args = parser.parse_args()
    
    confirm = input(f"Are you sure you want to POWEROFF all the hosts in info file: {args.host_info_file}? (y/n): ")
    if confirm.lower() == 'y':
        main(args.host_info_file)
    else:
        print("Operation cancelled.")