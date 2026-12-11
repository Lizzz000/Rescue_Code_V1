import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omni_console.teleop_state import TeleopState


def test_3dof_non_spam_lease() -> None:
    st = TeleopState(max_linear=0.5, max_wz=2.0, lease_s=0.3, stop_burst_s=0.2)
    assert st.sample_to_publish(1.0) is None

    cmd = st.set_command(0.6, 0.8, -5.0, 1.0)
    assert math.isclose(math.hypot(cmd.vx, cmd.vy), 0.5, rel_tol=1e-6)
    assert math.isclose(cmd.vx, 0.3, rel_tol=1e-6)
    assert math.isclose(cmd.vy, 0.4, rel_tol=1e-6)
    assert cmd.wz == -2.0

    # Lease expires -> stop burst then silence
    stop = st.sample_to_publish(1.35)
    assert stop is not None and stop.vx == 0.0 and stop.vy == 0.0 and stop.wz == 0.0
    assert st.sample_to_publish(1.60) is None


if __name__ == '__main__':
    test_3dof_non_spam_lease()
    print('test_omni_console PASSED')
