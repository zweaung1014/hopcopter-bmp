# PidControlRaw's warning when a sample comes over 0.2 s after the last (hopcopter turns it off
# with debug_prints: its flight PIDs are made anew every tick, so it warns every tick)
VERBOSE = True


def saturation_fcn(a, min_value, max_value):
    if a > max_value:
        a = max_value
    if a < min_value:
        a = min_value
    return a


class PidControlRaw(object):
    def __init__(self, kp, ki, kd, constant, i_saturate_min, i_saturate_max):

        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.constant = constant
        self.desired_x = 0
        self.desired_x_dot = 0
        self.error_x_int = 0
        self.i_saturate_min = i_saturate_min
        self.i_saturate_max = i_saturate_max

        self.time_delay = -1

    def update_reference(self, desired_x, desired_x_dot):
        self.desired_x = desired_x
        self.desired_x_dot = desired_x_dot

    def update_error(self, x, x_dot, abstime):
        dt = abstime - self.time_delay
        self.time_delay = abstime

        if dt > 0.2:
            dt = 0
            if VERBOSE:
                print('warning: sample time =', dt, 's > 0.2 s, integrator disable ')

        error_x = self.desired_x - x
        error_x_dot = self.desired_x_dot - x_dot
        self.error_x_int = saturation_fcn(self.error_x_int + error_x * dt, self.i_saturate_min, self.i_saturate_max)

        u_x = self.kp * error_x + self.ki * self.error_x_int + self.kd * error_x_dot + self.constant        
        return u_x
