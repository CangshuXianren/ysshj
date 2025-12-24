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



import getpass
import os
import rospy
import signal
import psutil
import time
from fkie_node_manager_daemon.monitor import Service, grpc_msg
import fkie_multimaster_msgs.grpc.monitor_pb2_grpc as mgrpc
import fkie_multimaster_msgs.grpc.monitor_pb2 as mmsg


class MonitorServicer(mgrpc.MonitorServiceServicer):

    def __init__(self, settings):
        rospy.loginfo("Create monitor servicer")
        mgrpc.MonitorServiceServicer.__init__(self)
        self._monitor = Service(settings)
        self._suspendedprocess = dict()

    def stop(self):
        self._monitor.stop()

    def GetSystemDiagnostics(self, request, context):
        rosmsg = self._monitor.get_system_diagnostics(request.level, request.timestamp)
        return grpc_msg(rosmsg)

    def GetSystemWarnings(self, request, context):
        rosmsg = self._monitor.get_system_diagnostics(2, 0)
        return grpc_msg(rosmsg)

    def GetDiagnostics(self, request, context):
        rosmsg = self._monitor.get_diagnostics(request.level, request.timestamp)
        return grpc_msg(rosmsg)

    def GetWarnings(self, request, context):
        rosmsg = self._monitor.get_diagnostics(2, 0)
        return grpc_msg(rosmsg)

    def KillProcess(self, request, context):
        os.kill(request.pid, signal.SIGKILL)
        reply = mmsg.Empty()
        return reply
    def SuspendProcess(self, request, context):
        rospy.logdebug("SuspendProcess-------------")
        #os.kill(request.pid, signal.SIGSTOP)
        reply = mmsg.ReturnStatus()
        reply.status = True
        try:
            process = psutil.Process(request.pid)
        except psutil.NoSuchProcess:  # Catch the error caused by the process no longer existing
            return reply
        
        #status = os.waitpid(request.pid, os.WSTOPPED)
        # 把暂停的进程加入字典，临时存下来
        # TODO 这里不管成功不成功，都把进程信息加入字典。因为有可能现在暂停失败，但是以后成功了。
        self._suspendedprocess[request.nodename]= request.pid

        os.kill(request.pid, signal.SIGTSTP)
        rospy.loginfo("Suspended process named %s, pid %d: SUCCESS", request.nodename, request.pid)
        reply.status = True
        return reply

        # 尝试10次
        '''
        for _ in range(10):
            process.suspend()
            # 这里判断是否成功暂停，不是很可信。如果返回成功，则一定成功了。如果返回失败了，不一定代表真的失败了。
            time.sleep(1)
            if process.status() == psutil.STATUS_STOPPED:
                rospy.loginfo("Suspended process named %s, pid %d: SUCCESS", request.nodename, request.pid)
                reply.status = True
                return reply
        # 10次后还是失败
        rospy.loginfo("Suspended process named %s, pid %d: FAIL", request.nodename, request.pid)
        reply.status = False
        return reply
        '''
    def GetSuspendProcesses(self, request, context):
        reply = mmsg.ProcessInfoArray()
        for k,v in self._suspendedprocess.items():
            process = mmsg.ProcessInfo()
            process.nodename = k
            process.pid = v
            reply.processes.append(process)
        return reply

    def ResumeProcess(self, request, context):
        reply = mmsg.Pid()
        # 进程被恢复，从字典中删除
        if  self._suspendedprocess.__contains__(request.nodename):
            pid = self._suspendedprocess[request.nodename]
            try:
                process = psutil.Process(pid)
                # 不删除，可能暂时恢复不成功，如删除了，后续就没法再次去恢复了。
                #del self._suspendedprocess[request.nodename]
                for _ in range(10):
                    process.resume()
                    time.sleep(1)
                    if process.status() != psutil.STATUS_STOPPED:
                        del self._suspendedprocess[request.nodename]
                        rospy.loginfo("Resume a suspended process named %s, pid %d: SUCCESS", request.nodename, pid)
                        reply.pid = pid
                        return reply
                reply.pid = 0
                rospy.loginfo("Resume a suspended process named %s, pid %d: FAIL", request.nodename, pid)
            except psutil.NoSuchProcess:  # Catch the error caused by the process no longer existing
                reply.pid = 0
                rospy.loginfo("Resume a suspended process named %s, pid %d: Which is no longer existing", request.nodename, pid)
                del self._suspendedprocess[request.nodename]
            return reply
        else:
            reply.pid = -1
            rospy.loginfo("Try to resume a suspended process named %s, which is not in the suspended process list", request.nodename)
        return reply

    def GetUser(self, request, context):
        reply = mmsg.User()
        reply.user = getpass.getuser()
        return reply
