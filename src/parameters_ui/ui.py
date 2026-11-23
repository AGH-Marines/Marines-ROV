#!/usr/bin/env python3
"""
PID tuning UI (PyQt5). One row per PID, columns = parameters.
Runs as its own ROS 2 node: every change in the UI is published on the topic
TOPIC as diagnostic_msgs/KeyValue (key="yaw.kp", value="2.5") - only the value
that changed. The drone node subscribes to that topic and updates the matching
PID object.
"""
import sys

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QApplication, QDoubleSpinBox, QGridLayout,
                             QLabel, QSlider, QWidget)

try:
    import rclpy
    from diagnostic_msgs.msg import KeyValue
except ImportError:
    rclpy = None

# ---- EDIT HERE ----------------------------------------------------------
TOPIC = "pid_update"           # must match the topic in the drone node

PID_NAMES = ["x", "y", "z", "roll", "pitch", "yaw"]

# parameter: (start value, min, max, step)
PARAMS = {
    "kp": (1.0, 0.0, 50.0, 0.01),
    "ki": (0.0, 0.0, 10.0, 0.001),
    "kd": (0.0, 0.0, 20.0, 0.01),
}
# -------------------------------------------------------------------------


# ---- publishing ---------------------------------------------------------
class PidPublisher:
    """Own ROS 2 node with one publisher. Publishing needs no spinning."""

    def __init__(self):
        self.node = None
        if rclpy is None:
            print("rclpy not found - values are only printed.")
            return
        rclpy.init()
        self.node = rclpy.create_node("pid_tuner_ui")
        self.pub = self.node.create_publisher(KeyValue, TOPIC, 10)

    def publish(self, pid_name, param_name, new_value):
        if self.node is None:
            print(pid_name, param_name, new_value)
            return
        self.pub.publish(KeyValue(key=f"{pid_name}.{param_name}",
                                  value=str(new_value)))

    def close(self):
        if self.node is not None:
            self.node.destroy_node()
            rclpy.shutdown()


publisher = PidPublisher()


def send_value(pid_name, param_name, new_value):
    """Called on every change, e.g. ("yaw", "kp", 2.35)."""
    publisher.publish(pid_name, param_name, new_value)


# ---- UI -----------------------------------------------------------------
class Cell(QWidget):
    """slider + spinbox for one value; keeps its own state, nothing global."""

    def __init__(self, pid_name, param_name):
        super().__init__()
        self.pid_name, self.param_name = pid_name, param_name
        start, self.lo, hi, self.step = PARAMS[param_name]
        lay = QGridLayout(self)
        lay.setContentsMargins(4, 0, 4, 0)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, round((hi - self.lo) / self.step))
        self.spin = QDoubleSpinBox()
        self.spin.setRange(self.lo, hi)
        self.spin.setSingleStep(self.step)
        self.spin.setDecimals(max(2, len(str(self.step).split(".")[-1])))
        lay.addWidget(self.slider, 0, 0)
        lay.addWidget(self.spin, 0, 1)
        lay.setColumnStretch(0, 1)
        self._show(start)
        self.slider.valueChanged.connect(lambda i: self._changed(self.lo + i * self.step))
        self.spin.valueChanged.connect(self._changed)

    def _show(self, v):
        self.slider.blockSignals(True)
        self.spin.blockSignals(True)
        self.spin.setValue(v)
        self.slider.setValue(round((v - self.lo) / self.step))
        self.slider.blockSignals(False)
        self.spin.blockSignals(False)

    def _changed(self, v):
        self._show(v)
        send_value(self.pid_name, self.param_name, v)


class PidWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PID tuner")
        self.resize(900, 600)
        grid = QGridLayout(self)
        grid.setColumnStretch(0, 0)
        for c, p in enumerate(PARAMS, start=1):
            grid.setColumnStretch(c, 1)          # equal width per parameter
            h = QLabel(p.upper())
            h.setAlignment(Qt.AlignCenter)
            grid.addWidget(h, 0, c)
        for r, name in enumerate(PID_NAMES, start=1):
            grid.setRowStretch(r, 1)             # equal height per PID
            grid.addWidget(QLabel(name.upper()), r, 0)
            for c, p in enumerate(PARAMS, start=1):
                grid.addWidget(Cell(name, p), r, c)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    w = PidWindow()
    w.show()
    code = app.exec_()
    publisher.close()
    sys.exit(code)