"""Host-side gripper position targets.

The K230 adapter may be locked while loaded, so host commands send this
explicit pulse value through its existing bounded set_pulse_us API.
"""

HAND_CLOSE_PULSE_US = 1100  # Approx. 10 mm from prior measurements; operator accepted the position, not ruler-verified.
GRASP_PULSE_US = 1700  # Previous 25 mm grasp setting; measured gap is too wide for that cube.
