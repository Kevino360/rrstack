#!/usr/bin/env python3
import sys, math, threading
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from PyQt5 import QtWidgets, QtGui, QtCore


class DashNode(Node):
    def __init__(self):
        super().__init__('dashboard')
        self.img = None
        self.scan = None
        self.odom = None
        self.map = None
        self.create_subscription(Image, '/camera/color/image_raw', lambda m: setattr(self, 'img', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), map_qos)


class Dashboard(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle('RoboRacer Dashboard')
        self.resize(1000, 760)
        self.cam = QtWidgets.QLabel('Camera: no data')
        self.lidar = QtWidgets.QLabel('LIDAR: no data')
        self.odom = QtWidgets.QLabel('Odometry: no data')
        self.grid = QtWidgets.QLabel('Map: no data')
        self.odom.setStyleSheet('font-family: monospace; font-size: 16px;')
        for w in (self.cam, self.lidar, self.grid):
            w.setAlignment(QtCore.Qt.AlignCenter)
            w.setMinimumSize(400, 300)
        layout = QtWidgets.QGridLayout(self)
        layout.addWidget(self.cam, 0, 0)
        layout.addWidget(self.lidar, 0, 1)
        layout.addWidget(self.odom, 1, 0)
        layout.addWidget(self.grid, 1, 1)
        t = QtCore.QTimer(self)
        t.timeout.connect(self.refresh)
        t.start(100)

    def show_img(self, label, qimg):
        pm = QtGui.QPixmap.fromImage(qimg)
        label.setPixmap(pm.scaled(label.size(), QtCore.Qt.KeepAspectRatio))

    def refresh(self):
        n = self.node
        m = n.img
        if m is not None and m.encoding in ('rgb8', 'bgr8'):
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].copy()
            q = QtGui.QImage(a.data, m.width, m.height, m.width * 3, QtGui.QImage.Format_RGB888)
            if m.encoding == 'bgr8':
                q = q.rgbSwapped()
            self.show_img(self.cam, q)
        s = n.scan
        if s is not None:
            self.draw_lidar(s)
        o = n.odom
        if o is not None:
            p, q_, v = o.pose.pose.position, o.pose.pose.orientation, o.twist.twist
            yaw = math.atan2(2 * (q_.w * q_.z + q_.x * q_.y), 1 - 2 * (q_.y ** 2 + q_.z ** 2))
            self.odom.setText(
                f'ODOMETRY\n\nx:     {p.x:8.2f} m\ny:     {p.y:8.2f} m\n'
                f'yaw:   {math.degrees(yaw):8.1f} deg\n'
                f'speed: {v.linear.x:8.2f} m/s\nturn:  {v.angular.z:8.2f} rad/s')
        g = n.map
        if g is not None and g.info.width > 0:
            d = np.array(g.data, dtype=np.int8).reshape(g.info.height, g.info.width)
            img = np.full(d.shape, 127, np.uint8)
            img[d == 0] = 255
            img[d > 50] = 0
            img = np.ascontiguousarray(np.flipud(img))
            q = QtGui.QImage(img.data, img.shape[1], img.shape[0], img.shape[1], QtGui.QImage.Format_Grayscale8)
            self.show_img(self.grid, q.copy())

    def draw_lidar(self, s):
        w, h = max(self.lidar.width(), 200), max(self.lidar.height(), 200)
        pm = QtGui.QPixmap(w, h)
        pm.fill(QtGui.QColor('black'))
        p = QtGui.QPainter(pm)
        cx, cy = w / 2, h / 2
        scale = min(w, h) / (2 * 6.0)  # shows 6 m radius
        p.setPen(QtGui.QColor(60, 60, 60))
        for r in (2, 4, 6):
            p.drawEllipse(QtCore.QPointF(cx, cy), r * scale, r * scale)
        p.setPen(QtGui.QColor(0, 255, 0))
        for i, r in enumerate(s.ranges):
            if math.isfinite(r) and s.range_min < r < s.range_max:
                a = s.angle_min + i * s.angle_increment
                x, y = r * math.cos(a), r * math.sin(a)
                p.drawPoint(QtCore.QPointF(cx - y * scale, cy - x * scale))
        p.setPen(QtGui.QColor('red'))
        p.drawEllipse(QtCore.QPointF(cx, cy), 4, 4)
        p.end()
        self.lidar.setPixmap(pm)


def main():
    rclpy.init()
    node = DashNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    app = QtWidgets.QApplication(sys.argv)
    d = Dashboard(node)
    d.show()
    code = app.exec_()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
