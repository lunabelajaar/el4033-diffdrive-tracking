"""Open-loop baseline.

Sends the reference velocities (v_r, omega_r) directly and ignores the tracking error.
It is not one of the compared methods; it shows how far slip alone pushes the robot
off the path when there is no feedback. Also used to test the experiment pipeline.

Every controller module in this folder must provide:
    make_controller(robot_params, ts) -> object with
        __call__(state, ref, t) -> [v_c, omega_c]
        reset()                 (optional, called before every run)
"""


class OpenLoop:
    def __call__(self, state, ref, t):
        return [ref[3], ref[4]]

    def reset(self):
        pass


def make_controller(robot_params, ts):
    return OpenLoop()
