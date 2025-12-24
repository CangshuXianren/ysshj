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



import psutil
import rospy
import time

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from fkie_node_manager_daemon.common import utf8
from .sensor_interface import SensorInterface

def secs2hours(secs):
    mm, ss = divmod(secs, 60)
    hh, mm = divmod(mm, 60)
    return "%d:%02d:%02d" % (hh, mm, ss)

class DemoActuator(SensorInterface):

    def __init__(self, hostname='', interval=1.0, warn_level=30.0):
        self.sensor_warn = warn_level
        self.data = 0
        SensorInterface.__init__(self, hostname, sensorname='Actuator', interval=interval)

    def reload_parameter(self, settings):
        self._interval = settings.param('sysmon/Actuator/interval', self._interval)


    def get_sensor_data(self):
        self.data = self.data + 1
        if self.data > 100:
            self.data = 0
        return self.data
    
    def check_sensor(self):
        try:

            diag_level = 0
            diag_vals = []
            diag_msg = 'warn at > %.2f%%' % (self.sensor_warn)
            warn_level = self.sensor_warn
            if diag_level == DiagnosticStatus.WARN:
                warn_level = warn_level * 1.1

            sensor_data = self.get_sensor_data()
            
            # 告警信息
            if sensor_data > warn_level:
                diag_msg = f'Actuator Data {sensor_data} exceeds (warn level > {self.sensor_warn})'
            diag_vals.append(KeyValue(key='Actuator Data [%]', value=sensor_data))

            # Update status
            with self.mutex:
                self._ts_last = time.time()
                self._stat_msg.level = diag_level
                self._stat_msg.values = diag_vals
                self._stat_msg.message = diag_msg
        except Exception as error:
            import traceback
            print(traceback.format_exc())
            rospy.logwarn("Actuator Data are not checked because of error: %s" % utf8(error))
            self._interval = 0
