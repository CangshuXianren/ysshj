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

class Battery(SensorInterface):

    def __init__(self, hostname='', interval=30.0, warn_level=30.0):
        self.battery_warn = warn_level
        SensorInterface.__init__(self, hostname, sensorname='Battery', interval=interval)

    def reload_parameter(self, settings):
        self._interval = settings.param('sysmon/Battery/interval', self._interval)



    def check_sensor(self):
        try:

            diag_level = 0
            diag_vals = []
            diag_msg = 'warn at < %.2f%%' % (self.battery_warn)
            warn_level = self.battery_warn
            if diag_level == DiagnosticStatus.WARN:
                warn_level = warn_level * 1.1

            sensor_battery = psutil.sensors_battery()
            
            # 无法获取电池信息
            if sensor_battery == None:
                percent = 100
                secsleft = 60*60*24
            else:
                percent = sensor_battery.percent
                secsleft = sensor_battery.secsleft

            # 告警信息
            if percent < warn_level:
                diag_msg = 'Battery charge = %s%%, time left =%s (warn level <%.2f)' % (percent, secs2hours(secsleft), self.battery_warn)
            diag_vals.append(KeyValue(key='Battery charge [%]', value=percent))
            diag_vals.append(KeyValue(key='time left', value=secs2hours(secsleft)))

            # Update status
            with self.mutex:
                self._ts_last = time.time()
                self._stat_msg.level = diag_level
                self._stat_msg.values = diag_vals
                self._stat_msg.message = diag_msg
        except Exception as error:
            import traceback
            print(traceback.format_exc())
            rospy.logwarn("Sensor battery are not checked because of error: %s" % utf8(error))
            self._interval = 0
