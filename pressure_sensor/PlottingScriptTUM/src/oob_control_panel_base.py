"""Collapsible Qt panel scaffolding shared by the control panels: layout, command sending, log."""
from PyQt5 import QtWidgets, QtCore
from datetime import datetime


class BaseCollapsibleControlPanel(QtWidgets.QWidget):
    """Base panel providing layout scaffolding, terminal log, and command dispatching.

    `command_queue` is the serial handler's queue; every command put on it is written to the device
    by that handler's reader thread. Subclasses add their groups to `container_layout`.
    """

    def __init__(self, command_queue=None, max_container_height=250, parent=None):
        super().__init__(parent)
        self.command_queue = command_queue

        self.main_layout = QtWidgets.QVBoxLayout(self)
        self.main_layout.setContentsMargins(0, 5, 0, 0)
        self.main_layout.setSpacing(0)

        # Toggle Button
        self.toggle_button = QtWidgets.QPushButton("Show Hardware Control Panel")
        self.toggle_button.setCheckable(True)
        self.toggle_button.setChecked(False)
        self.toggle_button.clicked.connect(self.toggle_panel)
        self.main_layout.addWidget(self.toggle_button)

        # Collapsible Container
        self.container = QtWidgets.QWidget()
        self.container_layout = QtWidgets.QHBoxLayout(self.container)
        self.container.setVisible(False)
        if max_container_height:
            self.container.setMaximumHeight(max_container_height)

        self.main_layout.addWidget(self.container)

        # Placeholders for generated widget dictionaries
        self.param_inputs = {}
        self.terminal_log = None

    def toggle_panel(self):
        """Shows or hides the panel body."""
        is_visible = self.toggle_button.isChecked()
        self.container.setVisible(is_visible)
        self.toggle_button.setText("Hide Hardware Control Panel" if is_visible else "Show Hardware Control Panel")

    @QtCore.pyqtSlot(str)
    def log_terminal(self, text):
        """Appends a timestamped line to the log group, keeping the scroll position if scrolled up.

        A Qt slot, so the reader thread can call it through QMetaObject.invokeMethod.
        """
        if not self.terminal_log:
            return

        scrollbar = self.terminal_log.verticalScrollBar()
        was_at_bottom = scrollbar.value() >= scrollbar.maximum() - 1
        saved_position = scrollbar.value()

        self.terminal_log.appendPlainText(f"[{datetime.now().strftime('%H:%M:%S')}] {text}")

        if not was_at_bottom:
            scrollbar.setValue(saved_position)

    def send_command(self, cmd):
        """Queues a complete command line (ending in a newline) and echoes it to the log."""
        if self.command_queue:
            self.command_queue.put(cmd)
        self.log_terminal(f"Sending: {cmd.strip()}")

    def send_param_command(self, key, widget):
        """Sends '<key> <value>' for a spin box."""
        cmd = f"{key} {widget.value()}\n"
        self.send_command(cmd)

    def send_action_command(self, key):
        """Sends the bare command '<key>'."""
        cmd = f"{key}\n"
        self.send_command(cmd)

    def send_prefixed_param_command(self, prefix, key, widget):
        """Sends '<prefix><key> <value>', the form the firmware's mov_/scale_/drift_ handlers expect."""
        if isinstance(widget, (QtWidgets.QSpinBox, QtWidgets.QDoubleSpinBox)):
            val_str = str(widget.value())
        elif isinstance(widget, QtWidgets.QComboBox):
            val_str = str(widget.currentIndex())
        elif isinstance(widget, QtWidgets.QLineEdit):
            val_str = widget.text().strip()
        else:
            return

        self.send_command(f"{prefix}{key} {val_str}\n")

    # =========================================================================
    # UI GROUP BUILDERS
    # =========================================================================

    def create_params_group(self, title, params_def):
        """
        Grid of unprefixed parameters, each with its own Sync button sending '<key> <value>'.

        params_def entries are (key, label, default) with two optional extras:
        (key, label, default, (min, max)) to override the default range, and a fifth element
        giving a tooltip - useful where the value is a mode rather than a magnitude.
        """
        group = QtWidgets.QGroupBox(title)
        group.setStyleSheet("font-weight: bold;")
        layout = QtWidgets.QGridLayout()
        inputs_dict = {}

        for i, entry in enumerate(params_def):
            key, label, default_val = entry[0], entry[1], entry[2]
            value_range = entry[3] if len(entry) > 3 else None
            tooltip = entry[4] if len(entry) > 4 else None

            if isinstance(default_val, int):
                spin = QtWidgets.QSpinBox()
                spin.setRange(*(value_range or (0, 255)))
            else:
                spin = QtWidgets.QDoubleSpinBox()
                spin.setRange(*(value_range or (0.0, 10.0)))
                spin.setSingleStep(0.1)
                if key == "ema":
                    spin.setSingleStep(0.001)
                    spin.setStepType(QtWidgets.QAbstractSpinBox.StepType.AdaptiveDecimalStepType)

            spin.setValue(default_val)
            spin.setFixedWidth(70)
            if tooltip:
                spin.setToolTip(tooltip)

            btn = QtWidgets.QPushButton("Sync")
            btn.clicked.connect(lambda _, k=key, w=spin: self.send_param_command(k, w))

            layout.addWidget(QtWidgets.QLabel(label), i, 0)
            layout.addWidget(spin, i, 1)
            layout.addWidget(btn, i, 2)
            inputs_dict[key] = spin

        layout.setRowStretch(len(params_def), 1)
        group.setLayout(layout)
        return group, inputs_dict

    def create_scroll_params_group(self, title, params_def, prefix):
        """
        Scrollable grid of typed parameter widgets, each with its own Sync button.

        params_def entries are (key, label, type, default, extra) where type is one of
        "int"    -> extra = (min, max, step)
        "double" -> extra = (min, max, step[, decimals])   decimals defaults to 2
        "combo"  -> extra = list of item labels, default is the selected index
        "text"   -> extra unused

        Every Sync sends '<prefix><key> <value>' over the serial command queue.
        """
        group = QtWidgets.QGroupBox(title)
        group.setStyleSheet("font-weight: bold;")

        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)

        scroll_widget = QtWidgets.QWidget()
        layout = QtWidgets.QGridLayout(scroll_widget)
        inputs = {}

        for i, (key, label, ptype, default_val, extra) in enumerate(params_def):
            if ptype == "int":
                widget = QtWidgets.QSpinBox()
                widget.setRange(extra[0], extra[1])
                widget.setSingleStep(extra[2])
                widget.setValue(default_val)
                widget.setFixedWidth(75)
            elif ptype == "double":
                widget = QtWidgets.QDoubleSpinBox()
                # Decimals must be set before the range and value, or both get rounded to the
                # default two places - which would silently mangle values like a 0.002 step size.
                widget.setDecimals(extra[3] if len(extra) > 3 else 2)
                widget.setRange(extra[0], extra[1])
                widget.setSingleStep(extra[2])
                widget.setValue(default_val)
                widget.setFixedWidth(75)
            elif ptype == "combo":
                widget = QtWidgets.QComboBox()
                widget.addItems(extra)
                widget.setCurrentIndex(default_val)
                widget.setFixedWidth(100)
            elif ptype == "text":
                widget = QtWidgets.QLineEdit()
                widget.setText(str(default_val))
                widget.setFixedWidth(75)
            else:
                continue

            btn = QtWidgets.QPushButton("Sync")
            btn.clicked.connect(
                lambda _, p=prefix, k=key, w=widget: self.send_prefixed_param_command(p, k, w))

            layout.addWidget(QtWidgets.QLabel(label), i, 0)
            layout.addWidget(widget, i, 1)
            layout.addWidget(btn, i, 2)
            inputs[key] = widget

        scroll.setWidget(scroll_widget)
        group_layout = QtWidgets.QVBoxLayout(group)
        group_layout.setContentsMargins(2, 5, 2, 2)
        group_layout.addWidget(scroll)

        return group, inputs

    def create_actions_group(self, title, actions_def):
        """Column of buttons; actions_def entries are (command, label)."""
        group = QtWidgets.QGroupBox(title)
        group.setStyleSheet("font-weight: bold;")
        layout = QtWidgets.QVBoxLayout()
        layout.setSpacing(8)

        for cmd_key, desc in actions_def:
            action_btn = QtWidgets.QPushButton(desc)
            action_btn.clicked.connect(lambda _, key=cmd_key: self.send_action_command(key))
            layout.addWidget(action_btn)

        layout.addStretch()
        group.setLayout(layout)
        return group

    def create_terminal_log_group(self, title="Hardware Response Log"):
        """Read-only log view that log_terminal() writes to; at most one per panel."""
        group = QtWidgets.QGroupBox(title)
        layout = QtWidgets.QVBoxLayout()

        self.terminal_log = QtWidgets.QPlainTextEdit()
        self.terminal_log.setReadOnly(True)
        self.terminal_log.setMaximumBlockCount(10000)
        self.terminal_log.setStyleSheet(
            "font-family: monospace; font-size: 11px; background-color: #222; color: #0f0;"
        )

        layout.addWidget(self.terminal_log)
        group.setLayout(layout)
        return group