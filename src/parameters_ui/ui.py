#!/usr/bin/env python3
"""Plain PID tuning UI (PyQt5). One row per PID, one column per parameter."""
import os
import sys
import tempfile
from pathlib import Path

import rclpy
import yaml
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (QApplication, QDoubleSpinBox, QGridLayout,
                             QHBoxLayout, QLabel, QMessageBox, QPushButton,
                             QSlider, QVBoxLayout, QWidget)
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters

# slider limits: parameter -> (min, max, step)
LIMITS = {
    "kp": (0.0, 50.0, 0.01),
    "ki": (0.0, 10.0, 0.001),
    "kd": (0.0, 20.0, 0.01),
    "out_limit": (0.0, 100.0, 0.5),
    "integral_tau": (0.0, 10.0, 0.1),
}


def get_parameters_file():
    script_path = Path(__file__).resolve()
    adjacent_file = script_path.with_name("parameters.yaml")
    if adjacent_file.is_file():
        return adjacent_file

    for parent in script_path.parents:
        source_file = parent / "src" / "parameters_ui" / "parameters.yaml"
        if source_file.is_file():
            return source_file

    return adjacent_file


PARAMETERS_FILE = get_parameters_file()


def load_start_values():
    with PARAMETERS_FILE.open(encoding="utf-8") as file:
        values = yaml.safe_load(file)

    if not isinstance(values, dict) or not values:
        raise ValueError(f"{PARAMETERS_FILE} must contain a mapping of PID values.")

    for pid_name, params in values.items():
        if not isinstance(pid_name, str) or not isinstance(params, dict):
            raise ValueError("Each PID in parameters.yaml must map to parameter values.")
        if set(params) != set(LIMITS):
            raise ValueError(
                f"PID '{pid_name}' must define exactly: {', '.join(LIMITS)}."
            )
        for param_name, value in params.items():
            lo, hi, _ = LIMITS[param_name]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{pid_name}.{param_name} must be a number.")
            if not lo <= value <= hi:
                raise ValueError(
                    f"{pid_name}.{param_name} must be between {lo} and {hi}."
                )
            params[param_name] = float(value)

    return values


START = load_start_values()


def save_values(values):
    PARAMETERS_FILE.parent.mkdir(parents=True, exist_ok=True)
    temporary_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            dir=PARAMETERS_FILE.parent,
            delete=False,
        ) as file:
            yaml.safe_dump(values, file, sort_keys=False)
            temporary_path = Path(file.name)
        os.replace(temporary_path, PARAMETERS_FILE)
    finally:
        if temporary_path is not None and temporary_path.exists():
            temporary_path.unlink()


class PIDTunerNode(Node):
    def __init__(self):
        super().__init__("pid_tuner_ui")
        self.parameter_client = self.create_client(
            SetParameters,
            "/pid_controller_node/set_parameters",
        )
        self._service_warning_shown = False
        self._initial_parameter_timer = self.create_timer(
            0.5, self._send_initial_parameters
        )

    def _send_initial_parameters(self):
        if not self.parameter_client.service_is_ready():
            return

        request = SetParameters.Request()
        request.parameters = [
            Parameter(
                name=f"pid_{pid_name}.{param_name}",
                value=float(value),
            ).to_parameter_msg()
            for pid_name, params in START.items()
            for param_name, value in params.items()
        ]
        future = self.parameter_client.call_async(request)
        future.add_done_callback(self._handle_parameter_response)
        self._initial_parameter_timer.cancel()

    def set_parameter(self, pid_name, param_name, value):
        if not self.parameter_client.service_is_ready():
            if not self._service_warning_shown:
                self.get_logger().warning(
                    "PID controller parameter services are unavailable; "
                    "start pid_controller_node before tuning."
                )
                self._service_warning_shown = True
            return

        self._service_warning_shown = False
        parameter = Parameter(
            name=f"pid_{pid_name}.{param_name}",
            value=float(value),
        )
        request = SetParameters.Request()
        request.parameters = [parameter.to_parameter_msg()]
        future = self.parameter_client.call_async(request)
        future.add_done_callback(self._handle_parameter_response)

    def _handle_parameter_response(self, future):
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"Failed to update PID parameter: {exc}")
            return

        for result in response.results:
            if not result.successful:
                self.get_logger().error(f"PID parameter update rejected: {result.reason}")


class Cell(QWidget):
    """slider + number box for one value."""

    def __init__(self, pid_name, param_name, set_parameter):
        super().__init__()
        self.pid_name, self.param_name = pid_name, param_name
        self.set_parameter = set_parameter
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
        self.set_parameter(self.pid_name, self.param_name, v)



class PidWindow(QWidget):
    def __init__(self, ros_node):
        super().__init__()
        self.ros_node = ros_node
        self.setWindowTitle("PID tuner")
        self.resize(1600, 800)
        layout = QVBoxLayout(self)
        toolbar = QHBoxLayout()
        toolbar.addStretch()
        save_all_button = QPushButton("Save All")
        save_all_button.clicked.connect(self.save_all)
        toolbar.addWidget(save_all_button)
        layout.addLayout(toolbar)

        grid = QGridLayout()
        layout.addLayout(grid)
        grid.setColumnStretch(0, 0)
        for c, param in enumerate(LIMITS, start=1):
            grid.setColumnStretch(c, 1)          # equal width per parameter
            title = QLabel(param.upper())
            title.setAlignment(Qt.AlignCenter)
            grid.addWidget(title, 0, c)

        self.cells = {}
        self.saved_values = {name: dict(params) for name, params in START.items()}
        for index, name in enumerate(START):
            row = 1 + index * 2
            grid.setRowStretch(row, 1)             # equal height per PID
            grid.addWidget(QLabel(name.upper()), row, 0)
            self.cells[name] = {}
            for c, param in enumerate(LIMITS, start=1):
                cell = Cell(name, param, self.set_pid_parameter)
                self.cells[name][param] = cell
                grid.addWidget(cell, row, c)

            save_button = QPushButton(f"Save {name.upper()}")
            save_button.clicked.connect(
                lambda checked=False, pid_name=name: self.save_pid(pid_name)
            )
            grid.addWidget(
                save_button, row + 1, 0, 1, len(LIMITS) + 1, Qt.AlignRight
            )

        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(self.spin_ros)
        self.ros_timer.start(10)

    def save_pid(self, pid_name):
        values = {
            name: dict(params)
            for name, params in self.saved_values.items()
        }
        values[pid_name] = {
            param_name: cell.spin.value()
            for param_name, cell in self.cells[pid_name].items()
        }
        self._save(values)

    def save_all(self):
        values = {
            pid_name: {
                param_name: cell.spin.value()
                for param_name, cell in pid_cells.items()
            }
            for pid_name, pid_cells in self.cells.items()
        }
        self._save(values)

    def _save(self, values):
        try:
            save_values(values)
        except OSError as exc:
            QMessageBox.critical(
                self, "Save failed", f"Could not save parameters:\n{exc}"
            )
            return

        self.saved_values = values

    def set_pid_parameter(self, pid_name, param_name, value):
        self.ros_node.set_parameter(pid_name, param_name, value)

    def spin_ros(self):
        rclpy.spin_once(self.ros_node, timeout_sec=0)

    def closeEvent(self, event):
        self.ros_timer.stop()
        self.ros_node.destroy_node()
        rclpy.shutdown()
        super().closeEvent(event)


if __name__ == "__main__":
    rclpy.init()
    ros_node = PIDTunerNode()
    app = QApplication(sys.argv)
    window = PidWindow(ros_node)
    window.show()
    sys.exit(app.exec_())