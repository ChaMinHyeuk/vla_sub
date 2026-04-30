from omni.isaac.core.utils.stage import open_stage
from omni.isaac.core import World
from omni.isaac.core.articulations import ArticulationView
from omni.isaac.core.utils.prims import define_prim
from pxr import UsdGeom, Sdf

# app/world.py 등 공용 유틸에 넣어두면 좋음
import omni.usd, omni.kit.app, omni.kit.commands as kitcmd
from pxr import Gf, Sdf

def ensure_lidar_prims(lidar_cfg: dict):
    """
    RTX LiDAR 프림이 스테이지에 없으면 생성한다.
    - lidar_cfg["prim_2d"], lidar_cfg["prim_3d"] 같은 절대 경로 사용
    - 이미 있으면 그대로 둔다 (삭제하지 않음)
    """
    app = omni.kit.app.get_app()
    stage = omni.usd.get_context().get_stage()

    def _create_if_missing(path: str, config: str, force_recreate: bool = False):
        if not path:
            return
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid() and not force_recreate:
            print(f"[LIDAR] already exists: {path}")
            return
        if prim and prim.IsValid() and force_recreate:
            print(f"[LIDAR] recreating: {path}")
            stage.RemovePrim(path)
            for _ in range(2):
                app.update()
        print(f"[LIDAR] creating: {path} with config={config}")
        ok, created = kitcmd.execute(
            "IsaacSensorCreateRtxLidar",
            path=path,                        # 절대 경로 필수
            config=config,                    # 예: "Example_Rotary" 또는 "RPLIDAR_S2E"
            translation=Gf.Vec3d(0, 0, 0),
            orientation=Gf.Quatd(1, 0, 0, 0),
            #apply_default_config=True 
        )
        for _ in range(3): app.update()
        print(f"[LIDAR] created ok={ok}, prim_valid={stage.GetPrimAtPath(path).IsValid()}")

    # 2D/3D prim이 동일하면 두 번째 recreate가 첫 번째를 덮어쓸 수 있으므로 방지
    prim_2d = lidar_cfg.get("prim_2d")
    prim_3d = lidar_cfg.get("prim_3d")
    if prim_2d and prim_3d and prim_2d == prim_3d:
        print(f"[LIDAR] WARNING: prim_2d and prim_3d are identical: {prim_2d}")
        print("[LIDAR] Use separate prim paths for stable 2D/3D outputs.")

    _create_if_missing(
        prim_2d,
        lidar_cfg.get("config_2d", "Example_Rotary_2D"),
        force_recreate=False,
    )
    if not (prim_2d and prim_3d and prim_2d == prim_3d):
        _create_if_missing(
            prim_3d,
            lidar_cfg.get("config_3d", "Example_Rotary"),
            force_recreate=False,
        )

class SimWorld:
    def __init__(self, usd_path: str, spot_prim: str, imu_dummy_prim: str,
                 fixed_time_step: bool, play_every_frame: bool, target_hz: int,
                 lidar_cfg: dict | None = None):
        
        import omni.usd
        import omni.timeline
        import carb.settings

        open_stage(usd_path)
        self.stage = omni.usd.get_context().get_stage()

        def _force_flat_2d_lidar(stage, prim_path: str):
            """USD에 저장된 elevationDeg 값을 0.0으로 강제 패치 (2D FlatScan 조건 충족)"""
            prim = stage.GetPrimAtPath(prim_path)
            if not prim or not prim.IsValid():
                print(f"[LIDAR] prim not found: {prim_path}", flush=True)
                return

            patched = False
            for attr in prim.GetAttributes():
                if "elevation" not in attr.GetName().lower():
                    continue
                try:
                    old_val = attr.Get()
                    is_iterable = hasattr(old_val, "__iter__") and not isinstance(old_val, (str, bytes, dict))
                    attr.Set([0.0 for _ in old_val] if is_iterable else 0.0)
                    print(f"[LIDAR] patched {attr.GetName()} to 0.0", flush=True)
                    patched = True
                except Exception as e:
                    print(f"[LIDAR] patch failed {attr.GetName()}: {e}", flush=True)

            if not patched:
                print(f"[LIDAR] no elevation attribute found on: {prim_path}", flush=True)

        def _find_articulation_root(stage, base_path: str) -> str | None:
            from pxr import Sdf, Usd, UsdPhysics
            base = stage.GetPrimAtPath(base_path)
            print(f"[DEBUG] base_path={base_path}, valid={base.IsValid() if base else False}")
            if not base.IsValid():
                # List what exists at top level
                for c in stage.GetPseudoRoot().GetChildren():
                    print(f"[DEBUG] top-level: {c.GetPath()}")
                    for cc in c.GetChildren():
                        print(f"[DEBUG]   {cc.GetPath()}")
                return None

            print(f"[DEBUG] children of {base_path}: {[c.GetName() for c in base.GetChildren()]}")
            for prim in Usd.PrimRange(base):
                has = prim.HasAPI(UsdPhysics.ArticulationRootAPI)
                if has:
                    print(f"[DEBUG] Found ArticulationRoot: {prim.GetPath()}")
                    return prim.GetPath().pathString
            print(f"[DEBUG] No ArticulationRoot found under {base_path}")
            return None

        settings = carb.settings.acquire_settings_interface()
        timeline = omni.timeline.get_timeline_interface()

        # 2D/3D LiDAR 프림이 없으면 설정값에 맞춰 생성
        if lidar_cfg:
            ensure_lidar_prims(lidar_cfg)

        # 2D LiDAR elevation 패치 (USD에 저장된 비-0값 수정)
        if lidar_cfg and lidar_cfg.get("prim_2d"):
            _force_flat_2d_lidar(self.stage, lidar_cfg["prim_2d"])

        if fixed_time_step:
            settings.set("/app/player/useFixedTimeStepping", True)
        timeline.set_play_every_frame(play_every_frame)
        settings.set("/app/player/targetRunLoopFrequency", int(target_hz))
        timeline.play()
        
        #define_prim("/World/Spot/base_link", "Xform")
        #define_prim(imu_dummy_prim, "Xform")
        define_prim("/World/odom", "Xform")

        spot_root = _find_articulation_root(self.stage, spot_prim)

        self.world = World()
        self.world.reset()

        if not spot_root:
            raise RuntimeError(f"[SimWorld] Could not find ArticulationRoot under '{spot_prim}'")
        self.spot = ArticulationView(prim_paths_expr=spot_root, name="spot_view")
        self.world.scene.add(self.spot)

        self.world.reset()
        self.world.play()

    def step(self, render=True):
        self.world.step(render=render)


