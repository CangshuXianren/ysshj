# Software License Agreement (BSD License)
#
# Copyright (c) 2018, Fraunhofer FKIE/CMS, Alexander Tiderko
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

import rospy
import time
import textwrap


from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from fkie_node_manager_daemon.common import utf8
from .sensor_interface import SensorInterface

from .node_info import NodeInfo

NODE_FIELDS   = [             'pid', 'get_cpu_percent', 'get_memory_percent', 'get_num_threads']
OUT_FIELDS    = ['node_name', 'pid', 'cpu_percent',     'memory_percent',     'num_threads'    ]
FORMAT_STRS   = ['%s',        '%s',  '%0.2f',           '%0.2f',              '%s'             ]
NODE_LABELS   = ['Node',      'PID', 'CPU %',           'Mem %',              'Num Threads'    ]
SORT_TYPE     = [str,         str,   float,             float,                float            ]
TOOLTIPS = {
        0: ('cmdline', lambda x: '\n'.join(textwrap.wrap(' '.join(x)))),
        3: ('memory_info', lambda x: ('Resident: %0.2f MiB, Virtual: %0.2f MiB' % (x[0] / 2**20, x[1] / 2**20)))
}

# 仅供测试用
def update_table():
	node_info = NodeInfo()
	infos = node_info.get_all_node_fields(NODE_FIELDS)
	for nx, info in enumerate(infos):
		print(nx)
		print(info)
		print("---------")


class RosNode(SensorInterface):

    def __init__(self, hostname='', interval=10.0, warn_level=0):
        self.rosnode_warn = warn_level
        SensorInterface.__init__(self, hostname, sensorname='RosNode', interval=interval)
        self.node_info = NodeInfo()
        self.node_info.get_all_node_fields(NODE_FIELDS)

    def reload_parameter(self, settings):
        pass


    def check_sensor(self):
        try:

            diag_level = 0
            diag_vals = []
            diag_msg = ''

            infos = self.node_info.get_all_node_fields(NODE_FIELDS)
            # nx 是0,1,2,3,....序号
            # info是每一行的值，类型是dict
            for nx, info in enumerate(infos):
                # cmdline、memory_info格式转换
                # 这里把格式转换提前做了，在GUI中就可以直接使用
                for _, (key, func) in TOOLTIPS.items():
                    info[key]= func(info[key])
                diag_vals.append(KeyValue(key=str(nx), value=str(info))) #把int, dict都转成str；在GUI中再转回来
            # Update status
            with self.mutex:
                self._ts_last = time.time()
                self._stat_msg.level = diag_level
                self._stat_msg.values = diag_vals
                self._stat_msg.message = diag_msg
        except Exception as error:
            import traceback
            print(traceback.format_exc())
            rospy.logwarn("RosNode infomation are not checked because of error: %s" % utf8(error))
            self._interval = 0
