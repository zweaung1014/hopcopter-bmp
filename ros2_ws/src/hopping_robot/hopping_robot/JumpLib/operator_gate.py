"""Start, stop and watchdogs for the real robot (docs/hardware_plan.md, "hopcopter on hardware").

In the sim the controller runs from the first tick (mode 'auto': nothing here acts). On the robot
(mode 'button') it waits for the operator, who holds the robot still until lio_anchor is ready,
presses Start and lets go:
- Start (the start button's press, or /hopcopter/start) is refused until the state is fresh and
  lio_anchor has published that the world frame is defined (require_anchor).
- Stop (the stop button, /hopcopter/stop, or a watchdog) cuts the motors and is latched: restart
  hopcopter to fly again.
- The watchdogs, while running: no state for state_timeout; the position jumping more than
  max_jump between two control ticks (a Vicon swap, a FAST-LIO jump); the body tilted more than
  max_tilt (it fell over); and, once a gamepad message has come, the gamepad silent for
  joy_timeout (joy_node publishes at 20 Hz while it has a gamepad).
Times are a monotonic clock [s]. Pure Python, unit-tested in test/test_operator_gate.py."""

import math


class OperatorGate:
    def __init__(self, mode='auto', start_button=1, stop_button=0, state_timeout=0.05,
                 max_jump=0.3, max_tilt=0.0, joy_timeout=0.0, require_anchor=True):
        if mode not in ('auto', 'button'):
            raise ValueError(f"start.mode must be 'auto' or 'button', not '{mode}'")
        self.mode = mode
        self.start_button = start_button
        self.stop_button = stop_button
        self.state_timeout = state_timeout  # [s]
        self.max_jump = max_jump            # [m] between ticks; 0: off
        self.max_tilt = max_tilt            # [rad]; 0: off
        self.joy_timeout = joy_timeout      # [s]; 0: off
        self.running = mode == 'auto'
        self.latched = False
        self.why = ''                       # why it stopped
        self.anchor_ready = not require_anchor
        self._buttons = []
        self._joy_t = None
        self._state_t = None
        self._last_pos = None

    def note_state(self, t):
        """A state message came at t."""
        self._state_t = t

    def state_fresh(self, t):
        return self._state_t is not None and t - self._state_t <= self.state_timeout

    def start_blocker(self, t):
        """Why Start would be refused at t (a short fixed text), or None."""
        if self.latched:
            return f'stopped ({self.why}): restart hopcopter to fly again'
        if self._state_t is None:
            return 'no state yet (hopcopter_state)'
        if not self.state_fresh(t):
            return f'the state is older than {1e3 * self.state_timeout:.0f} ms'
        if not self.anchor_ready:
            return 'lio_anchor is not ready: hold the robot still until it is'
        return None

    def request_start(self, t):
        """Start at t. Returns ('start', why) or ('refused', why), or None when there is nothing to
        do (the sim, or already running)."""
        if self.mode == 'auto' or self.running:
            return None
        why = self.start_blocker(t)
        if why is not None:
            return 'refused', why
        self.running = True
        self._last_pos = None
        return 'start', 'operator start'

    def stop(self, why):
        """Stop and latch. Returns ('stop', why), or None in the sim or when already stopped."""
        if self.mode == 'auto' or self.latched:
            return None
        was_running = self.running
        self.running = False
        self.latched = True
        self.why = why
        return ('stop', why) if was_running else ('stop', why + ' (before start)')

    def joy(self, buttons, t):
        """A gamepad message at t. The stop button down stops (('stop', why)); the start button's
        press asks to start (('request', 'start button')): the caller checks and starts."""
        prev, self._buttons = self._buttons, list(buttons)
        self._joy_t = t
        if self.mode == 'auto':
            return None

        def down(i, b):
            return 0 <= i < len(b) and bool(b[i])

        if down(self.stop_button, buttons):
            return self.stop('stop button')
        if down(self.start_button, buttons) and not down(self.start_button, prev):
            return None if self.running else ('request', 'start button')
        return None

    def tick(self, t, pos, tilt):
        """One control tick at t with the state's position and the body's tilt [rad]: the watchdogs.
        Returns ('stop', why) if one fired."""
        if self.mode == 'auto' or not self.running:
            return None
        last, self._last_pos = self._last_pos, pos
        if not self.state_fresh(t):
            age = math.inf if self._state_t is None else t - self._state_t
            return self.stop(f'no state for {1e3 * age:.0f} ms')
        if self.max_jump > 0.0 and last is not None and math.dist(pos, last) > self.max_jump:
            return self.stop(f'the state jumped {math.dist(pos, last):.2f} m in one tick')
        if self.max_tilt > 0.0 and tilt > self.max_tilt:
            return self.stop(f'tilted {math.degrees(tilt):.0f} deg')
        joy_age = math.inf if self._joy_t is None else t - self._joy_t
        if self.joy_timeout > 0.0 and self._joy_t is not None and joy_age > self.joy_timeout:
            return self.stop(f'no gamepad message for {joy_age:.1f} s')
        return None


def parse_firmware_params(text):
    """'group.name=value, group.name=value' (commas or spaces between them) -> [(name, value)]:
    an int value unless it has a '.', 'e' or 'E', else a float. crazyflie_server declares a
    firmware parameter with the firmware's type, so an int one must be given as an int."""
    out = []
    for item in text.replace(',', ' ').split():
        name, sep, value = item.partition('=')
        group, _, field = name.partition('.')
        if not sep or name.count('.') != 1 or not value or not group or not field:
            raise ValueError(f"firmware parameter '{item}' is not 'group.name=value'")
        try:
            out.append((name, float(value) if any(c in value for c in '.eE') else int(value)))
        except ValueError:
            raise ValueError(f"firmware parameter '{item}': '{value}' is not a number") from None
    return out
