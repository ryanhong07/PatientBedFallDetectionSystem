"""Fixed, minimal control panel wired to the simple serial handler's command queue."""
from oob_control_panel_base import BaseCollapsibleControlPanel

import oob_serial_handler_simple as bsh

class CollapsibleControlPanel(BaseCollapsibleControlPanel):
    """FPS and transition time, the calibrate/restart actions, and the response log."""

    def __init__(self, parent=None):
        super().__init__(command_queue=bsh.command_queue, max_container_height=200, parent=parent)

        # 1. Basic Hardware Parameters
        params_def = [
            ("fps", "FPS:", 10),
            ("transition_time", "Transition Time:", 1.5)
        ]
        self.cmd_group, self.inputs = self.create_params_group("Hardware Parameters", params_def)
        self.container_layout.addWidget(self.cmd_group)

        # 2. Basic Hardware Actions
        no_param_commands = [
            ("calibrate_flat", "Calibrate"),
            ("calibrate_headrest", "Calibrate Headrest"),
            ("calibrate_legrest", "Calibrate Legrest"),
            ("calibrate_both_rests", "Calibrate Both Rests"),
            ("restart_esp", "Restart the ESP"),
            ("restart_stm", "Restart the STM")
        ]
        self.actions_group = self.create_actions_group("Hardware Actions", no_param_commands)
        self.container_layout.addWidget(self.actions_group)

        # 3. Terminal Log
        self.log_group = self.create_terminal_log_group("Hardware Response Log")
        self.container_layout.addWidget(self.log_group, stretch=1)