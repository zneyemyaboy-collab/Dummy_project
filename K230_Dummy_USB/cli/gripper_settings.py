"""Host-side gripper position targets.

The K230 adapter may be locked while loaded, so host commands send this
explicit pulse value through its existing bounded set_pulse_us API.
"""

HAND_CLOSE_PULSE_US = 1100  # Approx. 10 mm from prior measurements; operator accepted the position, not ruler-verified.
GRASP_PULSE_US = 1300  # 25 mm cube grasp: no-load gap about 20-25 mm (2026-10-05); 1700 measured 45-50 mm and cannot hold it.
