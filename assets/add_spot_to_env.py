"""
환경 USD에 Spot_Final.usd를 /World/Spot으로 추가하는 스크립트.

사용법:
  python add_spot_to_env.py <환경USD경로> [x] [y] [z] [rot_x] [rot_y] [rot_z]

예시:
  python add_spot_to_env.py /path/to/warehouse.usd
  python add_spot_to_env.py /path/to/warehouse.usd 5 5 0.5
  python add_spot_to_env.py /path/to/warehouse.usd 5 5 0.5 0 0 90
"""

import sys, math
from pxr import Usd, UsdGeom, Gf

SPOT_USD = "/home/cmh/projects/SpotATS_ws~/assets/Spot_Final.usd"
SPOT_PRIM = "/World/Spot"
SPOT_REF_PRIM = "/Root/Spot"
CAMERA_PRIM = f"{SPOT_PRIM}/body/Camera"


def add_spot(env_usd: str, x: float = 0, y: float = 0, z: float = 0,
             rx: float = 0, ry: float = 0, rz: float = 0):
    s = Usd.Stage.Open(env_usd)

    # /World 없으면 생성
    if not s.GetPrimAtPath("/World").IsValid():
        UsdGeom.Xform.Define(s, "/World")
        print("Created /World")

    # 이미 있으면 제거
    if s.GetPrimAtPath(SPOT_PRIM).IsValid():
        s.RemovePrim(SPOT_PRIM)
        print(f"Removed existing {SPOT_PRIM}")

    # Spot_Final.usd의 /Root/Spot을 /World/Spot으로 참조
    sp = UsdGeom.Xform.Define(s, SPOT_PRIM).GetPrim()
    sp.GetReferences().AddReference(SPOT_USD, SPOT_REF_PRIM)

    # 카메라가 spot_edit.usd에 없더라도 환경 레이어에서 보강해 ROS 카메라 그래프가 깨지지 않게 함
    if not s.GetPrimAtPath(CAMERA_PRIM).IsValid():
      cam = UsdGeom.Camera.Define(s, CAMERA_PRIM)
      cam_xf = UsdGeom.Xformable(cam.GetPrim())
      cam_xf.ClearXformOpOrder()
      cam_xf.AddTranslateOp().Set(Gf.Vec3d(0.35, 0.0, 0.2))
      cam_xf.AddRotateXYZOp().Set(Gf.Vec3f(0.0, 0.0, 0.0))
      print(f"Created fallback camera prim: {CAMERA_PRIM}")

    # 위치 + 회전 설정
    xf = UsdGeom.Xformable(sp)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    xf.AddRotateXYZOp().Set(Gf.Vec3f(rx, ry, rz))

    s.GetRootLayer().Save()
    print(f"Added {SPOT_PRIM} at ({x}, {y}, {z}) rot=({rx}, {ry}, {rz}) -> {env_usd}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python add_spot_to_env.py <env.usd> [x] [y] [z]")
        sys.exit(1)

    env = sys.argv[1]
    x = float(sys.argv[2]) if len(sys.argv) > 2 else 0
    y = float(sys.argv[3]) if len(sys.argv) > 3 else 0
    z = float(sys.argv[4]) if len(sys.argv) > 4 else 0
    rx = float(sys.argv[5]) if len(sys.argv) > 5 else 0
    ry = float(sys.argv[6]) if len(sys.argv) > 6 else 0
    rz = float(sys.argv[7]) if len(sys.argv) > 7 else 0
    add_spot(env, x, y, z, rx, ry, rz)
