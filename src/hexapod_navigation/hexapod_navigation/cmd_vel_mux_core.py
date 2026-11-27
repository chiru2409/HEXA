"""Priority logic for choosing between joystick and Nav2 velocity (no ROS)."""


class CmdVelMux:
    """Who drives: e-stop > joystick override > moving joystick > Nav2 > stop.

    * Holding the walk deadman (LB) means "I am driving": output follows the
      joystick even when the stick is centred (so the robot stops).
    * Back button latches an e-stop, Start releases it.
    """

    def __init__(self, timeout_s=0.5, eps=1e-3):
        self.timeout, self.eps = timeout_s, eps
        self.teleop = (0.0, 0.0, 0.0)
        self.nav = (0.0, 0.0, 0.0)
        self.t_teleop = self.t_nav = -1e9
        self.override = False
        self.estop = False

    @staticmethod
    def _nonzero(v, eps):
        return any(abs(c) > eps for c in v)

    def on_teleop(self, now, vx, vy, wz):
        self.teleop, self.t_teleop = (vx, vy, wz), now

    def on_nav(self, now, vx, vy, wz):
        self.nav, self.t_nav = (vx, vy, wz), now

    def on_buttons(self, override, estop_btn, release_btn):
        self.override = bool(override)
        if estop_btn:
            self.estop = True
        elif release_btn:
            self.estop = False

    def output(self, now):
        zero = (0.0, 0.0, 0.0)
        teleop_fresh = now - self.t_teleop <= self.timeout
        nav_fresh = now - self.t_nav <= self.timeout
        if self.estop:
            return zero, 'estop'
        if self.override:
            return (self.teleop if teleop_fresh else zero), 'teleop'
        if teleop_fresh and self._nonzero(self.teleop, self.eps):
            return self.teleop, 'teleop'
        if nav_fresh:
            return self.nav, 'nav'
        return zero, 'idle'
