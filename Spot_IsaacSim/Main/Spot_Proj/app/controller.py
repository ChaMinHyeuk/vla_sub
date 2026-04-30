import numpy as np
import omni.graph.core as og
from pathlib import Path


class RobotController:
    def __init__(self, spot_view, spot_action_scale: float,
                 debug: bool = True, log_every_n: int = 120, dump_dir: str | None = None):
        """
        Spot articulation: 다리 12 DOF (fl_hx..hr_kn)
        """
        self.spot = spot_view
        self.spot_scale = float(spot_action_scale)
        self.default_pos = self.spot.get_joint_positions()[0].copy()

        self.DEBUG = bool(debug)
        self._log_every_n = int(log_every_n)
        self._apply_count = 0
        if dump_dir is None:
            dump_dir = Path(__file__).resolve().parents[1] / "logs"
        self.dump_dir = Path(dump_dir)
        self.dump_dir.mkdir(parents=True, exist_ok=True)

        try:
            self._spot_dof = int(len(self.spot.get_joint_positions()[0]))
        except Exception:
            self._spot_dof = 0

        self._leg_idx = list(range(min(12, self._spot_dof)))

        if self.DEBUG:
            spot_names = []
            try:
                spot_names = getattr(self.spot, "get_dof_names", lambda: [])()
            except Exception:
                pass
            print(f"[SPOT] dof={self._spot_dof}, names={spot_names}")

    # ─────────────────────────────────────────────────────────────────────
    # 그래프 입력
    # ─────────────────────────────────────────────────────────────────────
    @staticmethod
    def read_twist_from_graph():
        try:
            lin_attr = og.Controller.attribute("/SpotActionGraph/SubscribeTwist.outputs:linearVelocity")
            ang_attr = og.Controller.attribute("/SpotActionGraph/SubscribeTwist.outputs:angularVelocity")
            if not lin_attr or not lin_attr.is_valid() or not ang_attr or not ang_attr.is_valid():
                return 0.0, 0.0, 0.0
            lin = og.Controller.get(lin_attr)
            ang = og.Controller.get(ang_attr)
            if lin is None or ang is None or len(lin) < 3 or len(ang) < 3:
                return 0.0, 0.0, 0.0
            vx, vy, _ = lin
            _, _, vz = ang
            return float(vx), float(vy), float(vz)
        except Exception:
            return 0.0, 0.0, 0.0

    @staticmethod
    def teleop_from_keys(pressed, lin_speed, yaw_speed):
        vx = lin_speed if 'up' in pressed else (-lin_speed if 'down' in pressed else 0.0)
        vy = lin_speed if 'q' in pressed else (-lin_speed if 'e' in pressed else 0.0)
        # Support both arrow keys and A/D for yaw commands.
        qz = 0.0
        if ('left' in pressed) or ('a' in pressed):
            qz += yaw_speed
        if ('right' in pressed) or ('d' in pressed):
            qz -= yaw_speed
        return np.array([vx, vy, 0.0], dtype=np.float32), float(qz)

    # ─────────────────────────────────────────────────────────────────────
    # 메인 제어
    # ─────────────────────────────────────────────────────────────────────
    def apply_actions(self, policy_action):
        q_spot = self.spot.get_joint_positions()[0].copy()
        pa = np.asarray(policy_action, dtype=np.float32).ravel()
        if len(self._leg_idx) > 0:
            if pa.size < len(self._leg_idx):
                pa = np.pad(pa, (0, len(self._leg_idx) - pa.size), mode="constant")
            pa_leg = pa[:len(self._leg_idx)]
            q_spot[self._leg_idx] = self.default_pos[self._leg_idx] + pa_leg * self.spot_scale
        self.spot.set_joint_position_targets(q_spot)
        self._apply_count += 1

    @staticmethod
    def trigger_graph_impulse():
        try:
            og.Controller.set(og.Controller.attribute("/SpotActionGraph/OnImpulseEvent.state:enableImpulse"), True)
        except Exception:
            pass
