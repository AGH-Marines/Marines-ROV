#!/usr/bin/env python3
"""Plain PID tuning UI (PyQt5). One row per PID, one column per parameter."""
import sys

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QApplication, QDoubleSpinBox, QGridLayout,
                             QLabel, QSlider, QWidget)

# ---- EDIT HERE ----------------------------------------------------------
# starting values: one row per PID
START = {
    "x": {"kp": 10.0, "ki": 0.3, "kd": 0.5, "out_limit": 60.0, "integral_tau": 3.0},
    "y": {"kp": 7.0, "ki": 0.5, "kd": 1.0, "out_limit": 60.0, "integral_tau": 3.0},
    "z": {"kp": 10.0, "ki": 0.4, "kd": 0.5, "out_limit": 60.0, "integral_tau": 0.0},
    "roll": {"kp": 15.0, "ki": 0.5, "kd": 2.0, "out_limit": 40.0, "integral_tau": 0.0},
    "pitch": {"kp": 15.0, "ki": 0.5, "kd": 2.0, "out_limit": 40.0, "integral_tau": 0.0},
    "yaw": {"kp": 3.0, "ki": 0.05, "kd": 0.9, "out_limit": 30.0, "integral_tau": 0.0},
}

# slider limits: parameter -> (min, max, step)
LIMITS = {
    "kp": (0.0, 50.0, 0.01),
    "ki": (0.0, 10.0, 0.001),
    "kd": (0.0, 20.0, 0.01),
    "out_limit": (0.0, 100.0, 0.5),
    "integral_tau": (0.0, 10.0, 0.1),
}
# -------------------------------------------------------------------------


class Cell(QWidget):
    """slider + number box for one value."""

    def __init__(self, pid_name, param_name):
        super().__init__()
        self.pid_name, self.param_name = pid_name, param_name
        self.lo, hi, self.step = LIMITS[param_name]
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
        self._show(START[pid_name][param_name])
        self.slider.valueChanged.connect(lambda i: self._changed(self.lo + i * self.step))
        self.spin.valueChanged.connect(self._changed)

    def _show(self, v):
        """Update slider and number box without triggering each other."""
        self.slider.blockSignals(True)
        self.spin.blockSignals(True)
        self.spin.setValue(v)
        self.slider.setValue(round((v - self.lo) / self.step))
        self.slider.blockSignals(False)
        self.spin.blockSignals(False)

    def _changed(self, v):
        self._show(v)



class PidWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("PID tuner")
        self.resize(1600, 800)
        grid = QGridLayout(self)
        grid.setColumnStretch(0, 0)
        for c, param in enumerate(LIMITS, start=1):
            grid.setColumnStretch(c, 1)          # equal width per parameter
            title = QLabel(param.upper())
            title.setAlignment(Qt.AlignCenter)
            grid.addWidget(title, 0, c)
        for r, name in enumerate(START, start=1):
            grid.setRowStretch(r, 1)             # equal height per PID
            grid.addWidget(QLabel(name.upper()), r, 0)
            for c, param in enumerate(LIMITS, start=1):
                grid.addWidget(Cell(name, param), r, c)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = PidWindow()
    window.show()
    sys.exit(app.exec_())