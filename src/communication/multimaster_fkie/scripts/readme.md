# 远程部署文件

```sh
# 准备压缩包，tar.gz格式
cd ~/git
COPYFILE_DISABLE=1 tar -zcv --no-xattrs  --exclude=".*" --exclude="__pycache__" -f multimaster_fkie.tar.gz multimaster_fkie

cd ~/git/codeup
COPYFILE_DISABLE=1 tar -zcv --no-xattrs  --exclude=".*" --exclude="__pycache__" -f first_ws.tar.gz first_ws
```

```sh
#远程部署
python upload_all_file.py hosts_info_16.txt file_paths_file.txt
```

注意，在运行时会提示：

```text
Do you want to clear the remote target directories before extraction? (Y/N)
```

加入目录文件信息为：

```text
~/git/multimaster_fkie.tar.gz,~/zju/src/multimaster_fkie.tar.gz
~/git/codeup/first_ws.tar.gz,~/zju/src/first_ws.tar.gz
```

- 如果选择Y，那么所有~/zju/src/目录下的所有内容均会被删除。
- 如果选择N，那么~/zju/src/目录下的文件不会被删除，仅仅会覆盖。此时，假设远程目录 xx 中原有文件 a 和 b，而压缩包中包含 xx/a 和 xx/c，经过解压操作后，目标目录中会包含a、b、 c文件，因为解压缩只会覆盖原文件，不会删除多余的文件。


# 其他自动化脚本

- 自动设置时间
```sh
python set_all_host_time.py hosts_info_16.txt
```
也可以用它来确认系统是否开机，是否可以联通。


- 自动设置主机名
```sh
python set_all_hostnames.py hosts_info_16.txt FULL
```

- 自动停止discovery和node_manager_daemon
```sh
python stop_all_host_discovery.py hosts_info_16.txt
```

- 自动启动discovery和node_manager_daemon
```sh
python start_all_host_discovery.py hosts_info_16.txt
```

- 自动停止airsim
```sh
python stop_all_host_airsim.py hosts_info_8_airsim.txt
```

- 自动启动airsim
```sh
python start_all_host_airsim.py hosts_info_8_airsim.txt
```
