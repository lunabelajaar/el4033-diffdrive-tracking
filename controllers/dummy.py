"""Dummy controller for testing the experiment pipeline.

Pure feed-forward: it sends the reference velocities and ignores the tracking error.
It is NOT one of the compared methods; it shows how much slip alone pushes the
robot off the path when there is no feedback.

Every controller module in this folder must provide:
    make_controller(robot_params, ts) -> object with
        __call__(state, ref, t) -> [v_c, omega_c]
        reset()                 (optional, called before every run)
"""


class FeedForward:
    def __call__(self, state, ref, t):
        return [ref[3], ref[4]]

    def reset(self):
        pass


def make_controller(robot_params, ts):
    return FeedForward()
