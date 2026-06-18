import numpy as np
from scipy.spatial.transform import Rotation, Slerp


class Filter:
    """First-order low-pass filter for pose smoothing.

    Position uses complementary filter; rotation uses Slerp.
    ``comp_ratio`` is the weight of the OLD state (0 = no smoothing, 1 = frozen).
    Default ``comp_ratio=0.6`` means 60%% old value + 40%% new value.
    """

    def __init__(self, state: np.ndarray, comp_ratio: float = 0.6):
        self.pos_state = np.array(state[:3], dtype=np.float64)
        self.ori_state = np.array(state[3:6], dtype=np.float64)
        self.comp_ratio = comp_ratio  # weight of old state

    def __call__(self, next_state: np.ndarray) -> np.ndarray:
        alpha = self.comp_ratio
        self.pos_state = (
            self.pos_state * alpha
            + next_state[:3] * (1.0 - alpha)
        )
        rot_interp = Slerp(
            [0, 1],
            Rotation.from_rotvec(
                np.stack([self.ori_state, next_state[3:6]], axis=0)
            ),
        )
        self.ori_state = rot_interp([1.0 - alpha])[0].as_rotvec()
        return np.concatenate([self.pos_state, self.ori_state])
