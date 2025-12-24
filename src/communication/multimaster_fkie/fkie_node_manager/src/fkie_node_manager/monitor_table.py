from python_qt_binding.QtCore import Signal, Qt, QRect, QSize
from python_qt_binding.QtGui import QBrush, QColor, QIcon, QPalette, QPixmap
import os
import rospy

import fkie_node_manager as nm

from fkie_node_manager_daemon.common import interpret_path, replace_paths, utf8
from fkie_node_manager_daemon.host import get_hostname
try:
    from python_qt_binding.QtGui import QFrame, QLabel, QPushButton, QTableWidget, QTableWidgetItem
    from python_qt_binding.QtGui import QHeaderView, QHBoxLayout, QVBoxLayout, QSpacerItem, QSizePolicy
except Exception:
    from python_qt_binding.QtWidgets import QFrame, QLabel, QPushButton, QTableWidget, QTableWidgetItem
    from python_qt_binding.QtWidgets import QHeaderView, QHBoxLayout, QVBoxLayout, QSpacerItem, QSizePolicy


# ###############################################################################
# #############                  CapabilityHeader                  ##############
# ###############################################################################
class MonitorHeader(QHeaderView):
    '''
    This class is used for visualization of robots or resources in header of
    the resources table. Furthermore U{QtGui.QHeaderView.paintSection()<https://srinikom.github.io/pyside-docs/PySide/QtGui/QHeaderView.html#PySide.QtGui.PySide.QtGui.QHeaderView.paintSection>} method is
    overridden to paint the images in background of the cell.
    '''

    select_signal = Signal(int)
    '''the signal is emitted by click on a header to show a description.'''

    def __init__(self, orientation, parent=None):
        QHeaderView.__init__(self, orientation, parent)
        self._data = []
        '''@ivar: a list with dictionaries C{dict('cfgs': [], 'name': str, 'displayed_name': str, 'type': str, 'description': str, 'images': [QtGui.QPixmap])}'''
        if orientation == Qt.Horizontal:
            self.setDefaultAlignment(Qt.AlignHCenter | Qt.AlignBottom)
        elif orientation == Qt.Vertical:
            self.setDefaultAlignment(Qt.AlignLeft | Qt.AlignBottom)
        self.controlWidget = []


    def mousePressEvent(self, event):
        if event.button() == 1:  # Left mouse button
            if self.orientation() == 0:  # Horizontal header
                row = self.logicalIndexAt(event.pos())
                self.select_signal.emit(row)
            else:  # Vertical header
                column = self.logicalIndexAt(event.pos())
                self.select_signal.emit(column)
        super().mousePressEvent(event)


    def index(self, name):
        '''
        Returns the index of the object stored with given name
        :param str name: the name of the item
        :return: the index or -1 if the item was not found
        :rtype: int
        '''
        for index, entry in enumerate(self._data):
            if entry['name'] == name:
                return index
        return -1

    def paintSection(self, painter, rect, logicalIndex):
        '''
        The method paint the robot or capability images in the backgroud of the cell.
        :see: U{QtGui.QHeaderView.paintSection()<https://srinikom.github.io/pyside-docs/PySide/QtGui/QHeaderView.html#PySide.QtGui.PySide.QtGui.QHeaderView.paintSection>}
        '''
        painter.save()
        QHeaderView.paintSection(self, painter, rect, logicalIndex)
        painter.restore()

        if logicalIndex in range(len(self._data)) and self._data[logicalIndex]['images']:
            if len(self._data[logicalIndex]['images']) == 1:
                pix = self._data[logicalIndex]['images'][0]
                pix = pix.scaled(rect.width(), rect.height() - 20, Qt.KeepAspectRatio, Qt.SmoothTransformation)
                self.style().drawItemPixmap(painter, rect, 5, pix)
            elif len(self._data[logicalIndex]['images']) > 1:
                new_rect = QRect(rect.left(), rect.top(), rect.width(), (rect.height() - 20) / 2.)
                pix = self._data[logicalIndex]['images'][0]
                pix = pix.scaled(new_rect.width(), new_rect.height(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
                self.style().drawItemPixmap(painter, new_rect, 5, pix)
                new_rect = QRect(rect.left(), rect.top() + new_rect.height(), rect.width(), new_rect.height())
                pix = self._data[logicalIndex]['images'][1]
                pix = pix.scaled(new_rect.width(), new_rect.height(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
                self.style().drawItemPixmap(painter, new_rect, 5, pix)

    def insertSortedItem(self, name, displayed_name):
        '''
        Insert the new item with given name at the sorted position and return the index of
        the item.
        :param str name: the name of the new item
        :return: index of the inserted item
        :rtype: int
        '''
        new_dict = {'cfgs': [], 'name': name, 'displayed_name': displayed_name, 'type': '', 'description': '', 'images': []}
        for index, item in enumerate(self._data):
            if item['displayed_name'].lower() > displayed_name.lower():
                self._data.insert(index, new_dict)
                return index
        self._data.append(new_dict)
        return len(self._data) - 1

    def count(self):
        '''
        :return: The count of items in the header.
        :rtype: int
        '''
        return len(self._data)
    
SPECIAL_SENSOR = {"RosNode"}
class MonitorTable(QTableWidget):
    def __init__(self, parent=None):
        QTableWidget.__init__(self, parent)
        
        self._robotHeader = MonitorHeader(Qt.Horizontal, self)
        #self._robotHeader.mouse_press_signal.connect(self.mouse_pressed)
        self.setHorizontalHeader(self._robotHeader)
        self._robotHeader.select_signal.connect(self.selectColumn)

        self._resourceHeader = MonitorHeader(Qt.Vertical, self)
        #self._resourceHeader.mouse_press_signal.connect(self.mouse_pressed)
        self.setVerticalHeader(self._resourceHeader)
        self._resourceHeader.select_signal.connect(self.selectRow)

    def selectRow(self, row):
        self.clearSelection()
        for col in range(self.columnCount()):
            item = self.item(row, col)
            item.setSelected(True)
            
    def selectColumn(self, column):
        self.clearSelection()
        for row in range(self.rowCount()):
            item = self.item(row, column)
            item.setSelected(True)


    def update_system_diagnostics(self, diagnostics):
        #print(diagnostics)
        #return
        for diagnostic in diagnostics.status:
            # 处理横轴，机器人
            robot_name = diagnostic.hardware_id
            robot_index = self._robotHeader.index(robot_name)
            # 没有找到机器人的index，表示是一个新的机器人
            if robot_index == -1:
                robot_index = self._robotHeader.insertSortedItem(robot_name, robot_name)
                #self._robotHeader._data[robot_index]['image']=
                self.insertColumn(robot_index)
                itemRobot = QTableWidgetItem()
                itemRobot.setSizeHint(QSize(96, 96))
                self.setHorizontalHeaderItem(robot_index, itemRobot)
                self.horizontalHeaderItem(robot_index).setText(robot_name)
            # 处理纵轴，资源对象
            diag_name = diagnostic.name
            # 有些sensor不需要再这里显示，直接跳过
            if diag_name in SPECIAL_SENSOR:
                continue
            diag_index =  self._resourceHeader.index(diag_name)
            values = diagnostic.values
            # 没有找到资源的index，表示是一个新的资源
            if diag_index == -1:
                diag_index = self._resourceHeader.insertSortedItem(diag_name, diag_name)
                self.insertRow(diag_index)
                self.setRowHeight(diag_index, 96)
                itemDiag = QTableWidgetItem()
                itemDiag.setSizeHint(QSize(156, 156))
                self.setVerticalHeaderItem(diag_index, itemDiag)
                self.verticalHeaderItem(diag_index).setText(diag_name)
                """ # 该资源第一次出现，为所有的robot增加该item
                for i in range(self._robotHeader.count()+1):
                    item = QTableWidgetItem("-")
                    item.setFlags(item.flags() ^ Qt.ItemIsEditable)
                    item.setTextAlignment(Qt.AlignCenter)
                    self.setItem(diag_index, i, item) """
            # 如果该资源之前已经出现过，则直接修改，如果没有出现过，则添加
            if self.item(diag_index, robot_index) is None:
                item = QTableWidgetItem("-")
                item.setFlags(item.flags() ^ Qt.ItemIsEditable)
                item.setTextAlignment(Qt.AlignCenter)
                self.setItem(diag_index, robot_index, item)
            # 设置显示的内容
            try:
                text  = ''
                if diag_name == "CPU Load":
                    for v in values:
                        if v.key == "Avg [%]":
                            text = v.value + "%"
                            break
                elif diag_name == "CPU Temperature":
                    for v in values:
                        if v.key == "Max [degree]":
                            text = v.value + "℃"
                            break
                elif diag_name == "HDD Usage" or diag_name == "Memory Usage":
                    for v in values:
                        if v.key == "Free [%]":
                            text = str(100.00 - int(float(v.value))) + "%"
                            break
                elif diag_name == "Network Load":
                    for v in values:
                        if v.key != "Timestamp":
                            text += v.key + v.value + "\n"
                elif diag_name == "Battery":
                    for v in values:
                        if v.key == "Battery charge [%]":
                            text = v.value + "%"
                            break
                elif diag_name == "Sensor":
                    for v in values:
                        if v.key == "Sensor Data [%]":
                            text = v.value + "%"
                            break
                elif diag_name == "Actuator":
                    for v in values:
                        if v.key == "Actuator Data [%]":
                            text = v.value + "%"
                            break

                else:
                    text = "?"
                self.item(diag_index, robot_index).setText(text)
            except Exception:
                import traceback
                print(traceback.format_exc())