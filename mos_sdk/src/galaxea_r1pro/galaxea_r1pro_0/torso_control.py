"""MOS single-axis lift. Relative goals resolve once in the locked worker."""


class TorsoControl:
    def __init__(self, backend):
        self._backend = backend

    def set_body_height(self, height, speed_rate=.3, **options):
        return self._backend.start_command("torso_control", "set_body_height",
            dict(options, height=height, speed_rate=speed_rate))

    def move_body_height(self, delta_height, speed_rate=.3, **options):
        return self._backend.start_command("torso_control", "move_body_height",
            dict(options, delta_height=delta_height, speed_rate=speed_rate))
