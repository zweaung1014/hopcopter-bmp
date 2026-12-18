class JumpingStateTrackerOnboard:
    """The hop's phase from the IMU's vertical acceleration and the vertical speed:
    jumping_state 1 falling, 2 stance, 3 climbing. The timer arguments are unused."""

    def __init__(self, acc_z_up_limit=0.6, z_dot_limit=0.1, controller_engage_time=0.1, controller_engage_ratio=0.2,
                 controller_engage_time_auto=True, powered_climbing_end_timer=0.2,  powered_failing_begin_timer=0.1):
        self.acc_z_up_limit = acc_z_up_limit
        self.acc_z_delay = 1
        self.jumping_state = 1
        self.jumping_state_old = 1
        self._predicted_max_altitude_time_flag = False
        self.z_dot_limit = z_dot_limit
        self.z_dot_delay = 0
        self.init_flag = False

    def step(self, acc_z, z_dot):
        self.jumping_state_old = self.jumping_state

        # falling to stance: acc_z crosses +-acc_z_up_limit outward
        if self.acc_z_delay < self.acc_z_up_limit < acc_z or self.acc_z_delay > - self.acc_z_up_limit > acc_z:
            self.jumping_state = 2

        # stance to climbing: acc_z crosses back inward
        if acc_z < self.acc_z_up_limit < self.acc_z_delay or acc_z > - self.acc_z_up_limit > self.acc_z_delay:
            self.jumping_state = 3
            self._predicted_max_altitude_time_flag = True

        # climbing to falling: the apex, where z_dot turns negative
        if self._predicted_max_altitude_time_flag and - self.z_dot_limit ** 2 < self.z_dot_delay * z_dot <= 0 and z_dot < 0 <= self.z_dot_delay:
            self.jumping_state = 1
            self._predicted_max_altitude_time_flag = False

        self.acc_z_delay = acc_z
        self.z_dot_delay = z_dot

    def init(self, ):
        if not self.init_flag:
            self.jumping_state = 1
            self.jumping_state_old = 1
            self.init_flag = True
