#!/usr/bin/env python3
# Software License Agreement (BSD License)
#
# Copyright (c) 2012, Fraunhofer FKIE/US, Alexander Tiderko
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of Fraunhofer nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import math
import os
import unittest
import rospy
import time
import yaml,ast


from fkie_node_manager_daemon.common import interpret_path
from fkie_node_manager_daemon.file_item import FileItem
from fkie_node_manager_daemon.server import GrpcServer
import fkie_node_manager_daemon.remote as remote
import fkie_node_manager_daemon.file_stub as fstub
import fkie_node_manager_daemon.launch_stub as lstub
import fkie_node_manager_daemon.settings_stub as sstub
import fkie_node_manager_daemon.monitor_stub as mstub
import fkie_node_manager_daemon.exceptions as exceptions


if __name__ == '__main__':

    url = 'localhost:12321'
    channel = remote.get_insecure_channel(url)
    ls = lstub.LaunchStub(channel)
    ss = sstub.SettingsStub(channel)
    ms = mstub.MonitorStub(channel)

    nodeName = "task_priority_manager"
    rospy.init_node(nodeName, log_level=rospy.INFO)

    rate = rospy.Rate(2)

    while not rospy.is_shutdown():
        rospy.loginfo(".................................................")
        rate.sleep()
        # 获取数据
        launchDescription_stream = ls.get_nodes(request_description=True)  #LaunchDescription
        yaml_stream = ss.get_config(['优先级抢占']) 
        monitor_status = ms.get_system_diagnostics()

        now = rospy.get_rostime()
        rospy.loginfo(f"Start  of manager priority task : %i s, %i ns", now.secs, now.nsecs)
        # 1、处理优先级抢占的设置信息
        yaml_dict = yaml.safe_load(yaml_stream)
        setting_cpu_load = yaml_dict['优先级抢占']['1.计算']['负载超过'][':value']
        setting_cpu_load_high_prio_task = yaml_dict['优先级抢占']['1.计算']['高优先级任务所使用的负载'][':value']
        setting_cpu_load_enable = yaml_dict['优先级抢占']['1.计算']['结束低优先级任务'][':value']

        rospy.logdebug(f"{setting_cpu_load},{setting_cpu_load_high_prio_task},{setting_cpu_load_enable}")

        if setting_cpu_load_enable == False:
            rospy.loginfo("Priority task manager is disabled. And continue to next epoch.")
            continue

        # 2、获取任务的优先级信息
        task_list = {'High': [], 'Medium': [], 'Low': []}

        # response.node_priority的格式是{'/led_strip': 'Medium', '/safety_sensors': 'Low', '/ubuntu': 'High'}
        for response in launchDescription_stream:
            #print(response.nodes)
            #print(response.node_res)
            #print(response.node_priority)
            for k,v in response.node_priority.items():
                task_list[v].append(k)
        
        rospy.logdebug(task_list)

        if not task_list['High']  or  not task_list['Low']:
            rospy.loginfo("High or Low priority task list is empty. And continue to next epoch.")
            continue
        # 3、获取任务的CPU占有率信息
        rosnode_list = []
        task_pid = {}
        task_list_cpu_percent = {'High': 0, 'Medium': 0, 'Low': 0}

        cpu_load_avg = 0

        # 获取到状态检测信息中的RosNode相关信息
        for item in monitor_status.status:
            if item.name == 'RosNode':
                rosnode_list = item.values
                break
        for item in monitor_status.status:
            if item.name == 'CPU Load':
                #print(item.values)
                #print(type(item.values)) 
                # item.values 是一个list，list内部是KeyValue类型的变量
                for key_value in item.values: 
                    if key_value.key == 'Avg [%]':
                        cpu_load_avg = float(key_value.value) #string 转 float
                break

        # 对RosNode这个list进行遍历，每一项是key:value。
        # 每一个value的结构{'num_threads': 5, 'cmdline': '/opt/ros/noetic/lib/rosout/rosout __name:=rosout\n__log:=/tmp/8c3709ec-817e-11ef-8248-ef8bdbe22ce0/rosout-1.log', 'pid': 1235, 'memory_info': 'Resident: 13.51 MiB, Virtual: 272.71 MiB', 'cpu_percent': 1.0, 'memory_percent': 0.3486044735054553, 'node_name': '/rosout'}
        # 但是都是string类型

        # 这里rosnodelist的最后一个是时间戳，例如 "22:17:54，需要去除。
        rospy.logdebug(rosnode_list)
        for n in rosnode_list[:-1]:
            data_dict = ast.literal_eval(n.value) # 将该字符串转换为字典
            node_name = data_dict['node_name']
            cpu_percent = data_dict['cpu_percent']
            pid = data_dict['pid']

            task_pid[node_name] = pid

            rospy.logdebug(f"\t,{node_name},{cpu_percent}")
            
            if node_name in task_list['High']:
                task_list_cpu_percent['High']+= cpu_percent
            elif node_name in task_list['Medium']:
                task_list_cpu_percent['Medium']+= cpu_percent
            elif node_name in task_list['Low']:
                task_list_cpu_percent['Low']+= cpu_percent
        rospy.logdebug(task_list_cpu_percent)

        flag = 0 # 0 代表恢复低优先级任务，1表示暂停低优先级任务
        if cpu_load_avg > setting_cpu_load*100:
            rospy.loginfo(f"CPU load {cpu_load_avg} is above the threshold {setting_cpu_load*100}")
            if task_list_cpu_percent['High'] >= setting_cpu_load_high_prio_task*100:
                rospy.loginfo(f"High priority task load {task_list_cpu_percent['High']} is above the threshold {setting_cpu_load_high_prio_task*100}. \n\
                              And resumeuspend the low priority task next epoch.")
                flag = 0
            else:
                rospy.loginfo(f"High priority task load {task_list_cpu_percent['High']} is below the threshold {setting_cpu_load_high_prio_task*100}. \n \
                And we are going to suspend the low priority task.")
                flag = 1
        else:
            rospy.loginfo(f"CPU load {cpu_load_avg} is below the threshold {setting_cpu_load*100}. \n \
                          And resumeuspend the low priority task next epoch")
            flag = 0
            
        
        end = rospy.get_rostime()
        rospy.loginfo(f"The low priority task: {task_list['Low']}")
        rospy.loginfo(f"End of manager priority task : %i s, %i ns", end.secs, end.nsecs)
        rospy.loginfo(f"Time used: :%i s, %i ms", end.secs - now.secs, (end.nsecs - now.nsecs)/1000000)

        # 恢复低优先级的任务
        if flag == 0:
            for item in task_list['Low']:
                ms.resume_process(node_name=item)
        # 暂停低优先级的任务
        elif flag ==1:
            for item in task_list['Low']:
                ms.suspend_process(pid=task_pid[item], nodename=item)