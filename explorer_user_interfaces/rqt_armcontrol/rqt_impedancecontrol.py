"""*  rqt_impedancecontrol.py
*  Copyright (C) 2026 Orthopus
*  All rights reserved.

Live tuning of each joint's impedance stiffness / damping, published on
/explorer_joint_N/config (orthopus_vesc_interfaces/msg/Config).
"""

import os
import sys
from functools import partial

import yaml
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from python_qt_binding.QtCore import QTimer, Signal
from python_qt_binding.QtWidgets import (
    QCheckBox,
    QDoubleSpinBox,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)
from rqt_gui.main import Main
from rqt_gui_py.plugin import Plugin

from orthopus_vesc_interfaces.msg import Config

JOINT_COUNT = 6
# Used when explorer_bringup's explorer_custom_controller.yaml can't be read
FALLBACK_STIFFNESS = [2.0, 2.5, 2.0, 1.0, 0.8, 0.3]
FALLBACK_DAMPING = [1.0, 1.5, 1.0, 0.5, 0.7, 0.2]
# Same upper bound as gravity_compensation_node's joint stiffness clamp
GAIN_MAX = 10.0
GAIN_STEP = 0.05
GAIN_DECIMALS = 3
# Config carries float32: values within this are considered equal
GAIN_TOLERANCE = 1e-4
PUBLISHER_CHECK_PERIOD_MS = 1000

COLOR_OK = "green"
COLOR_WARN = "darkorange"
COLOR_NONE = "gray"


def config_topic(joint_index):
    """Return the config topic of the joint at 0-based joint_index."""
    return f"/explorer_joint_{joint_index + 1}/config"


def read_bringup_gains():
    """Read the bringup gains from explorer_bringup's explorer_custom_controller.yaml.

    Returns (stiffness list, damping list, source description).
    """
    try:
        path = os.path.join(
            get_package_share_directory("explorer_bringup"),
            "config",
            "explorer_custom_controller.yaml",
        )
        with open(path) as yaml_file:
            settings = yaml.safe_load(yaml_file)["explorer_custom_controller"][
                "ros__parameters"
            ]["settings"]
        joints = [f"joint_{i + 1}" for i in range(JOINT_COUNT)]
        stiffness = [float(settings[j]["impedance_stiffness"]) for j in joints]
        damping = [float(settings[j]["impedance_damping"]) for j in joints]
        return stiffness, damping, path
    except (PackageNotFoundError, OSError, KeyError, TypeError, yaml.YAMLError):
        return FALLBACK_STIFFNESS, FALLBACK_DAMPING, "built-in fallback values"


class RqtImpedanceController(Plugin):
    """rqt GUI plugin to tune each joint's impedance stiffness / damping live."""

    # (joint index, stiffness, damping), emitted from the ROS executor thread so the
    # widgets are only ever touched from the Qt thread
    _config_received = Signal(int, float, float)

    def __init__(self, context):
        """Initialize the plugin."""
        super().__init__(context)
        self._context = context
        self._node = context.node
        self.setObjectName("Impedance Controller")

        # Prevents publishing while spin boxes are filled programmatically
        self._suppress_publish = False
        self._received = [None] * JOINT_COUNT

        self._widget = QWidget()
        self._widget.setObjectName("ImpedanceControllerUI")
        title = "Impedance Controller"
        if context.serial_number() > 1:
            title += f" ({context.serial_number()})"
        self._widget.setWindowTitle(title)
        self._build_ui()
        context.add_widget(self._widget)

        self._publishers = [
            self._node.create_publisher(Config, config_topic(i), 10)
            for i in range(JOINT_COUNT)
        ]
        self._subscriptions = [
            self._node.create_subscription(
                Config, config_topic(i), partial(self._on_config_msg, i), 10
            )
            for i in range(JOINT_COUNT)
        ]
        self._config_received.connect(self._on_config_received)

        self._publisher_check_timer = QTimer(self._widget)
        self._publisher_check_timer.timeout.connect(self._check_publishers)
        self._publisher_check_timer.start(PUBLISHER_CHECK_PERIOD_MS)

        self._load_bringup_values()

    # --- UI -------------------------------------------------------------------------

    def _build_ui(self):
        layout = QVBoxLayout(self._widget)

        grid = QGridLayout()
        for column, header in enumerate(
            ["Joint", "Stiffness", "Damping", "On topic", "Publishers"]
        ):
            grid.addWidget(QLabel(f"<b>{header}</b>"), 0, column)

        self._stiffness_boxes = []
        self._damping_boxes = []
        self._received_labels = []
        self._publisher_labels = []
        for i in range(JOINT_COUNT):
            row = i + 1
            stiffness_box = self._make_gain_box()
            damping_box = self._make_gain_box()
            stiffness_box.valueChanged.connect(partial(self._on_gain_changed, i))
            damping_box.valueChanged.connect(partial(self._on_gain_changed, i))
            received_label = QLabel()
            publisher_label = QLabel()

            grid.addWidget(QLabel(f"joint_{i + 1}"), row, 0)
            grid.addWidget(stiffness_box, row, 1)
            grid.addWidget(damping_box, row, 2)
            grid.addWidget(received_label, row, 3)
            grid.addWidget(publisher_label, row, 4)

            self._stiffness_boxes.append(stiffness_box)
            self._damping_boxes.append(damping_box)
            self._received_labels.append(received_label)
            self._publisher_labels.append(publisher_label)
            self._set_received_label(i)
        layout.addLayout(grid)

        buttons = QHBoxLayout()
        self._live_checkbox = QCheckBox("Live (send on change)")
        self._live_checkbox.setToolTip(
            "Send a joint's gains as soon as one of its values is validated "
            "(Enter, arrows or focus change)"
        )
        apply_button = QPushButton("Send all")
        apply_button.clicked.connect(self._publish_all)
        load_button = QPushButton("Load bringup values")
        load_button.clicked.connect(self._on_load_clicked)
        buttons.addWidget(self._live_checkbox)
        buttons.addStretch()
        buttons.addWidget(load_button)
        buttons.addWidget(apply_button)
        layout.addLayout(buttons)

        self._status_label = QLabel()
        self._status_label.setWordWrap(True)
        layout.addWidget(self._status_label)
        layout.addStretch()

    def _make_gain_box(self):
        box = QDoubleSpinBox()
        box.setRange(0.0, GAIN_MAX)
        box.setSingleStep(GAIN_STEP)
        box.setDecimals(GAIN_DECIMALS)
        # Only emit valueChanged once a typed value is validated, so "1.5" isn't sent
        # as "1." first
        box.setKeyboardTracking(False)
        return box

    def _set_status(self, text):
        self._status_label.setText(text)

    # --- Values -----------------------------------------------------------------------

    def _set_values(self, stiffness, damping):
        self._suppress_publish = True
        try:
            for i in range(JOINT_COUNT):
                self._stiffness_boxes[i].setValue(stiffness[i])
                self._damping_boxes[i].setValue(damping[i])
        finally:
            self._suppress_publish = False
        for i in range(JOINT_COUNT):
            self._set_received_label(i)

    def _load_bringup_values(self):
        stiffness, damping, source = read_bringup_gains()
        self._set_values(stiffness, damping)
        self._set_status(f"Loaded bringup values from {source}")

    def _on_load_clicked(self):
        self._load_bringup_values()
        if self._live_checkbox.isChecked():
            self._publish_all()

    def _on_gain_changed(self, joint_index, _value):
        if self._suppress_publish or not self._live_checkbox.isChecked():
            self._set_received_label(joint_index)
            return
        self._publish(joint_index)

    # --- ROS ------------------------------------------------------------------------

    def _publish(self, joint_index):
        msg = Config()
        msg.timestamp = self._node.get_clock().now().to_msg()
        msg.impedance_control_stiffness = self._stiffness_boxes[joint_index].value()
        msg.impedance_control_damping = self._damping_boxes[joint_index].value()
        self._publishers[joint_index].publish(msg)
        self._set_status(
            f"Sent joint_{joint_index + 1}: stiffness "
            f"{msg.impedance_control_stiffness:.3f}, damping "
            f"{msg.impedance_control_damping:.3f}"
        )

    def _publish_all(self):
        for i in range(JOINT_COUNT):
            self._publish(i)
        self._set_status("Sent all joints")

    def _on_config_msg(self, joint_index, msg):
        # ROS executor thread: hand over to the Qt thread
        self._config_received.emit(
            joint_index, msg.impedance_control_stiffness, msg.impedance_control_damping
        )

    def _on_config_received(self, joint_index, stiffness, damping):
        self._received[joint_index] = (stiffness, damping)
        self._set_received_label(joint_index)

    def _set_received_label(self, joint_index):
        """Show the last gains seen on the topic, orange if they differ from the GUI."""
        label = self._received_labels[joint_index]
        received = self._received[joint_index]
        if received is None:
            label.setText(f"<span style='color:{COLOR_NONE}'>nothing yet</span>")
            label.setToolTip("No message seen on this topic since the GUI started")
            return
        stiffness, damping = received
        matches = (
            abs(stiffness - self._stiffness_boxes[joint_index].value()) < GAIN_TOLERANCE
            and abs(damping - self._damping_boxes[joint_index].value()) < GAIN_TOLERANCE
        )
        color = COLOR_OK if matches else COLOR_WARN
        label.setText(
            f"<span style='color:{color}'>{stiffness:.3f} / {damping:.3f}</span>"
        )
        label.setToolTip(
            "Last stiffness / damping seen on "
            f"{config_topic(joint_index)}"
            + ("" if matches else " (differs from the values above)")
        )

    def _check_publishers(self):
        """Flag joints whose config topic has another publisher than this GUI."""
        for i in range(JOINT_COUNT):
            count = self._node.count_publishers(config_topic(i))
            label = self._publisher_labels[i]
            if count > 1:
                label.setText(f"<span style='color:{COLOR_WARN}'>{count}</span>")
                label.setToolTip(
                    "Another node also publishes gains on this topic (e.g. "
                    "gravity_compensation_node with cartesian_impedance_publish_enable)"
                    ": it may overwrite the values sent from here"
                )
            else:
                label.setText(str(count))
                label.setToolTip("")

    # --- Qt / rqt methods -------------------------------------------------------------

    def shutdown_plugin(self):
        """Shutdown plugin."""
        self._publisher_check_timer.stop()
        for subscription in self._subscriptions:
            self._node.destroy_subscription(subscription)
        for publisher in self._publishers:
            self._node.destroy_publisher(publisher)

    def save_settings(self, plugin_settings, instance_settings):
        """Save settings."""
        instance_settings.set_value(
            "stiffness", [box.value() for box in self._stiffness_boxes]
        )
        instance_settings.set_value(
            "damping", [box.value() for box in self._damping_boxes]
        )
        instance_settings.set_value("live", self._live_checkbox.isChecked())

    def restore_settings(self, plugin_settings, instance_settings):
        """Restore settings, without sending anything to the robot."""
        stiffness = instance_settings.value("stiffness")
        damping = instance_settings.value("damping")
        if (
            isinstance(stiffness, list)
            and isinstance(damping, list)
            and len(stiffness) == JOINT_COUNT
            and len(damping) == JOINT_COUNT
        ):
            try:
                self._set_values(
                    [float(v) for v in stiffness], [float(v) for v in damping]
                )
                self._set_status(
                    "Restored the last session's values (not sent: use 'Send all')"
                )
            except ValueError:
                pass
        # Qt settings may store booleans as strings
        live = instance_settings.value("live")
        self._live_checkbox.setChecked(live in (True, "true"))


def main():
    """Run the plugin."""
    Main().main(sys.argv, standalone="rqt_armcontrol.rqt_impedancecontrol")


if __name__ == "__main__":
    main()
