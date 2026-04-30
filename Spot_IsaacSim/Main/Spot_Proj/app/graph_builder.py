# app/graph_builder.py
from pxr import Sdf
from omni.isaac.core.utils.extensions import enable_extension


class GraphBuilder:
    """
    Isaac Sim <-> ROS 2 브릿지용 OmniGraph를 구성합니다.
      - 카메라 RGB/CameraInfo 퍼블리시
      - Spot 제어(vel/joint), JointState 퍼블리시
      - Clock / IMU / Odometry / TF 트리 퍼블리시
      - RTX LiDAR(2D/3D) LaserScan/PointCloud 퍼블리시
    """
    def __init__(self, assets_cfg: dict, ros_cfg: dict):
        import omni.usd
        import omni.timeline
        

        self.assets = assets_cfg
        self.ros = ros_cfg

        # 타임라인 재생
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.play()

        # 스테이지 핸들
        self.stage = omni.usd.get_context().get_stage()

        # 필요한 익스텐션 활성화
        for ext in [
            "omni.anim.people",
            "omni.anim.graph.bundle",
            "omni.kit.scripting",
            "omni.anim.graph.ui",
            "omni.anim.graph.schema",
            "omni.anim.navigation.schema",
            "isaacsim.ros2.bridge",
            "omni.isaac.ros2_bridge",
            "omni.isaac.sensor",           # RTX LiDAR
            "omni.replicator.core",
        ]:
            try:
                enable_extension(ext)
            except Exception:
                # 없는 경우도 있으므로 무시
                pass

        # 익스텐션 로드 완료 대기
        import omni.kit.app
        omni.kit.app.get_app().update()
        omni.kit.app.get_app().update()

        # 캐릭터/애니메이션용 루트 (기존 코드 호환용)
        self._define_character_graph_roots()

    # --------------------------------------------------------------------- #
    # 내부 유틸
    # --------------------------------------------------------------------- #
    def _define_character_graph_roots(self):
        from omni.isaac.core.utils.prims import define_prim
        define_prim("/World/CustomGraph", "Xform")
        define_prim("/World/CustomGraph/CharacterAnimation", "Xform")
        define_prim("/World/CustomGraph/CharacterAnimation/AnimationGraph", "AnimationGraph")

    # --------------------------------------------------------------------- #
    # 카메라 ROS 퍼블리셔 그래프
    # --------------------------------------------------------------------- #
    def build_camera_ros_graph(self, graph_path: str = "/ActionGraph"):
        """
        - Replicator API로 Camera RenderProduct를 생성
        - ROS2CameraHelper / ROS2CameraInfoHelper로 RGB/Info 퍼블리시
        """
        import omni.graph.core as og
        import omni.replicator.core as rep
        import omni.kit.app
        keys = og.Controller.Keys
        topics = self.ros["topics"]
        frames = self.ros["frames"]
        
        # 카메라 경로 지정: 설정값 우선, 없으면 일반적인 후보를 순서대로 탐색
        primary_camera_prim = self.assets.get("camera_prim", "/World/Spot/body/Camera")
        camera_candidates = [
            primary_camera_prim,
            "/World/Spot/body/base_camera/Camera",
            "/World/Spot/body/Camera",
        ]
        camera_prim_path = next(
            (p for p in camera_candidates if self.stage.GetPrimAtPath(p).IsValid()),
            None,
        )
        if camera_prim_path is None:
            print(f"[CAMERA] WARNING: no valid camera prim found from candidates: {camera_candidates}. Skipping camera ROS graph.")
            return

        rp = rep.create.render_product(camera_prim_path, resolution=(640, 480))
        for _ in range(3):
            omni.kit.app.get_app().update()
        rp_path = rp.path
        print(f"[CAMERA] Using prim: {camera_prim_path}")
        print(f"[CAMERA] Render product: {rp_path}")

        (graph, _, _, _) = og.Controller.edit(
            {
                "graph_path": graph_path,
                "evaluator_name": "push",
                "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
            },
            {
                keys.CREATE_NODES: [
                    ("OnTick", "omni.graph.action.OnTick"),
                    ("cameraHelperRgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                    ("cameraHelperInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                ],

                keys.CONNECT: [
                    ("OnTick.outputs:tick", "cameraHelperRgb.inputs:execIn"),
                    ("OnTick.outputs:tick", "cameraHelperInfo.inputs:execIn"),
                ],

                keys.SET_VALUES: [
                    ("cameraHelperRgb.inputs:renderProductPath", rp_path),
                    ("cameraHelperInfo.inputs:renderProductPath", rp_path),

                    # RGB Helper 설정
                    ("cameraHelperRgb.inputs:frameId", frames["camera_frame"]),
                    ("cameraHelperRgb.inputs:topicName", topics["camera_rgb"]),
                    ("cameraHelperRgb.inputs:type", "rgb"),

                    # Camera Info Helper 설정
                    ("cameraHelperInfo.inputs:frameId", frames["camera_frame"]),
                    ("cameraHelperInfo.inputs:topicName", topics["camera_info"]),
                ],
            },
        )
        og.Controller.evaluate_sync(graph)
    # --------------------------------------------------------------------- #
    # --------------------------------------------------------------------- #
    # Spot 제어 + Clock/IMU/Odom/TF 그래프
    # --------------------------------------------------------------------- #
    def build_spot_ros_graph(self, graph_path: str = "/SpotActionGraph"):
        """
        - ROS2Context
        - Spot 제어: Twist 구독, JointState 구독/퍼블리시
        - Clock 퍼블리시
        - IMU 퍼블리시
        - Odometry 퍼블리시 (odom -> base_link)
        - TF 퍼블리시: 카메라/IMU, odom 트리
        """
        import omni.graph.core as og
        keys = og.Controller.Keys

        BODY_PRIM      = Sdf.Path(self.assets["body_prim"])
        CAMERA_BASE_PRIM = Sdf.Path(self.assets["camera_base_prim"])
        SPOT_PRIM      = Sdf.Path(self.assets["spot_prim"])
        CAMERA_PRIM    = Sdf.Path(self.assets["camera_prim"])
        IMU_PRIM       = Sdf.Path(self.assets["imu_prim"])
        ODOM_PRIM      = Sdf.Path("/World/odom")

        (graph, _, _, _) = og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnImpulseEvent", "omni.graph.action.OnImpulseEvent"),
                    ("Tick",           "omni.graph.action.OnPlaybackTick"),
                    ("Context",        "isaacsim.ros2.bridge.ROS2Context"),

                    # Spot 제어/상태
                    ("SubscribeJointState",     "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
                    ("ArticulationController",  "isaacsim.core.nodes.IsaacArticulationController"),
                    ("SubscribeTwist",          "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
                    ("SpotPublishJointState",   "isaacsim.ros2.bridge.ROS2PublishJointState"),

                    # Clock
                    ("ClockTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ClockPub",  "isaacsim.ros2.bridge.ROS2PublishClock"),

                    # IMU
                    ("OnTickIMU",       "omni.graph.action.OnTick"),
                    ("ImuComputeOdom",  "isaacsim.core.nodes.IsaacComputeOdometry"),
                    ("ImuReadSimTime",  "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("ImuPublish",      "isaacsim.ros2.bridge.ROS2PublishImu"),

                    # Odom
                    ("OdomCompute", "isaacsim.core.nodes.IsaacComputeOdometry"),
                    ("OdomPublish", "isaacsim.ros2.bridge.ROS2PublishOdometry"),

                    # TF (cam/imu)
                    ("TFReadTime_camimu", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("TFPubCam",          "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                    ("TFPubImu",          "isaacsim.ros2.bridge.ROS2PublishTransformTree"),

                    # TF (odom)
                    ("TFReadTime_odom", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("TFPubOdom",       "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                keys.CONNECT: [
                    # 초기화 (한 번)
                    ("OnImpulseEvent.outputs:execOut", "SubscribeJointState.inputs:execIn"),
                    ("OnImpulseEvent.outputs:execOut", "ArticulationController.inputs:execIn"),
                    ("OnImpulseEvent.outputs:execOut", "SpotPublishJointState.inputs:execIn"),
                    ("OnImpulseEvent.outputs:execOut", "SubscribeTwist.inputs:execIn"),
                    ("OnImpulseEvent.outputs:execOut", "ClockPub.inputs:execIn"),

                    # 컨텍스트
                    ("Context.outputs:context", "SubscribeJointState.inputs:context"),
                    ("Context.outputs:context", "SpotPublishJointState.inputs:context"),
                    ("Context.outputs:context", "ClockPub.inputs:context"),

                    # 조인트명
                    ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),

                    # Clock
                    ("ClockTime.outputs:simulationTime", "ClockPub.inputs:timeStamp"),

                    # IMU
                    ("OnTickIMU.outputs:tick", "ImuComputeOdom.inputs:execIn"),
                    ("OnTickIMU.outputs:tick", "ImuPublish.inputs:execIn"),
                    ("Context.outputs:context", "ImuPublish.inputs:context"),
                    ("ImuComputeOdom.outputs:orientation",        "ImuPublish.inputs:orientation"),
                    ("ImuComputeOdom.outputs:angularVelocity",    "ImuPublish.inputs:angularVelocity"),
                    ("ImuComputeOdom.outputs:linearAcceleration", "ImuPublish.inputs:linearAcceleration"),
                    ("ImuReadSimTime.outputs:simulationTime",     "ImuPublish.inputs:timeStamp"),

                    # Odom
                    ("Tick.outputs:tick", "OdomCompute.inputs:execIn"),
                    ("Tick.outputs:tick", "OdomPublish.inputs:execIn"),
                    ("Context.outputs:context", "OdomPublish.inputs:context"),
                    ("OdomCompute.outputs:position",        "OdomPublish.inputs:position"),
                    ("OdomCompute.outputs:orientation",     "OdomPublish.inputs:orientation"),
                    ("OdomCompute.outputs:linearVelocity",  "OdomPublish.inputs:linearVelocity"),
                    ("OdomCompute.outputs:angularVelocity", "OdomPublish.inputs:angularVelocity"),
                    ("ImuReadSimTime.outputs:simulationTime", "OdomPublish.inputs:timeStamp"),

                    # TF
                    ("Tick.outputs:tick", "TFPubCam.inputs:execIn"),
                    ("Tick.outputs:tick", "TFPubImu.inputs:execIn"),
                    ("Tick.outputs:tick", "TFPubOdom.inputs:execIn"),
                    ("Context.outputs:context", "TFPubCam.inputs:context"),
                    ("Context.outputs:context", "TFPubImu.inputs:context"),
                    ("Context.outputs:context", "TFPubOdom.inputs:context"),
                    ("TFReadTime_camimu.outputs:simulationTime", "TFPubCam.inputs:timeStamp"),
                    ("TFReadTime_camimu.outputs:simulationTime", "TFPubImu.inputs:timeStamp"),
                    ("TFReadTime_odom.outputs:simulationTime",   "TFPubOdom.inputs:timeStamp"),
                ],
                keys.SET_VALUES: [
                    # Spot 제어
                    ("ArticulationController.inputs:robotPath",   str(SPOT_PRIM)),
                    ("ArticulationController.inputs:targetPrim",  str(SPOT_PRIM)),
                    ("SubscribeJointState.inputs:topicName", self.ros["topics"]["joint_cmd"]),
                    ("SubscribeTwist.inputs:topicName",     self.ros["topics"]["cmd_twist"]),
                    ("SpotPublishJointState.inputs:topicName", self.ros["topics"]["spot_joint_state_pub"]),
                    ("SpotPublishJointState.inputs:targetPrim",   str(SPOT_PRIM)),

                    # IMU
                    ("ImuComputeOdom.inputs:chassisPrim", str(SPOT_PRIM)),
                    ("ImuPublish.inputs:frameId",   self.ros["frames"]["imu_frame"]),
                    ("ImuPublish.inputs:topicName", self.ros["topics"]["imu"]),
                    ("ImuPublish.inputs:publishOrientation",       True),
                    ("ImuPublish.inputs:publishAngularVelocity",   True),
                    ("ImuPublish.inputs:publishLinearAcceleration", True),
                    ("OnTickIMU.inputs:framePeriod", 0),
                    ("OnTickIMU.inputs:onlyPlayback", True),

                    # Odom
                    ("OdomCompute.inputs:chassisPrim", str(SPOT_PRIM)),
                    ("OdomPublish.inputs:topicName",    self.ros["topics"]["odom"]),
                    ("OdomPublish.inputs:odomFrameId",  self.ros["frames"]["odom"]),
                    ("OdomPublish.inputs:chassisFrameId", "body"),

                    # TF - Cam
                    ("TFPubCam.inputs:parentPrim",  str(BODY_PRIM)),
                    ("TFPubCam.inputs:targetPrims", [
                        str(CAMERA_BASE_PRIM),
                        str(CAMERA_PRIM),
                    ]),

                    # TF - IMU
                    ("TFPubImu.inputs:parentPrim",  str(BODY_PRIM)),
                    ("TFPubImu.inputs:targetPrims", [str(IMU_PRIM)]),

                    # TF - Odom
                    ("TFPubOdom.inputs:parentPrim",  str(ODOM_PRIM)),
                    ("TFPubOdom.inputs:targetPrims", [str(BODY_PRIM)]),
                ],
            },
        )
        og.Controller.evaluate_sync(graph)

    # --------------------------------------------------------------------- #
    # RTX LiDAR (2D/3D) ROS 퍼블리셔 그래프
    # --------------------------------------------------------------------- #
  
    def build_lidar_ros_graph(self, full_cfg: dict, graph_path: str = "/LidarGraph"):
        """
        Isaac Sim 5.0 + OmniLidar(OMSDK) 기준
        - OmniLidar prim은 rep.create.render_product(..., render_vars=[...])로 직접 생성 필요
        - IsaacCreateRenderProduct OGN 노드는 Camera 타입 전용 (OmniLidar에 미적용)
        - 2D: ROS2RtxLidarHelper(type="laser_scan")  -> topics["scan"]
        - 3D: ROS2RtxLidarHelper(type="point_cloud") -> topics["point_cloud"]
        """
        import omni.graph.core as og
        import omni.replicator.core as rep
        import omni.kit.app

        keys = og.Controller.Keys

        lidar   = full_cfg["sensors"]["lidar"]
        frames  = full_cfg["ros"]["frames"]
        topics  = full_cfg["ros"]["topics"]
        domain  = full_cfg.get("ros", {}).get("domain_id", None)

        # --- OmniLidar 렌더 프로덕트를 Python API로 직접 생성 ---
        # IsaacCreateRenderProduct OGN 노드는 Camera 타입 전용이므로 사용 불가
        rp_2d_path = None
        rp_3d_path = None

        if lidar.get("create_2d", True):
            rp_2d = rep.create.render_product(
                lidar["prim_2d"],
                resolution=(128, 128),
                render_vars=["GenericModelOutput", "RtxSensorMetadata"],
            )
            # rep.create.render_product가 async인 경우 대기
            for _ in range(3):
                omni.kit.app.get_app().update()
            rp_2d_path = rp_2d.path
            print(f"[LIDAR] RP_2D created: {rp_2d_path}")

        if lidar.get("create_3d", False):
            rp_3d = rep.create.render_product(
                lidar["prim_3d"],
                resolution=(128, 128),
                render_vars=["GenericModelOutput", "RtxSensorMetadata"],
            )
            for _ in range(3):
                omni.kit.app.get_app().update()
            rp_3d_path = rp_3d.path
            print(f"[LIDAR] RP_3D created: {rp_3d_path}")

        # --- OmniGraph: Tick → ROS2RtxLidarHelper (renderProductPath 직접 주입) ---
        create_nodes = [
            ("Tick",    "omni.graph.action.OnPlaybackTick"),
            ("Ctx",     "isaacsim.ros2.bridge.ROS2Context"),
        ]
        connect, setvals = [], []

        setvals += [("Ctx.inputs:useDomainIDEnvVar", False)]
        if domain is not None:
            setvals += [("Ctx.inputs:domainId", int(domain))]

        # ---------------- 2D LaserScan ----------------
        if rp_2d_path:
            create_nodes += [
                ("TFTime2D",   "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("TFLidar2D",  "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ("Lidar2D",    "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
            ]
            connect += [
                ("Tick.outputs:tick",               "Lidar2D.inputs:execIn"),
                ("Ctx.outputs:context",             "Lidar2D.inputs:context"),
                ("Tick.outputs:tick",               "TFLidar2D.inputs:execIn"),
                ("Ctx.outputs:context",             "TFLidar2D.inputs:context"),
                ("TFTime2D.outputs:simulationTime", "TFLidar2D.inputs:timeStamp"),
            ]
            setvals += [
                ("Lidar2D.inputs:enabled",           True),
                ("Lidar2D.inputs:renderProductPath", rp_2d_path),
                ("Lidar2D.inputs:type",              "laser_scan"),
                ("Lidar2D.inputs:topicName",         topics["scan"]),
                ("Lidar2D.inputs:frameId",           frames["base_scan"]),
                ("Lidar2D.inputs:fullScan",          False),
                ("Lidar2D.inputs:frameSkipCount",    0),
                ("Lidar2D.inputs:nodeNamespace",     ""),
                ("TFLidar2D.inputs:parentPrim",      str(self.assets["body_prim"])),
                ("TFLidar2D.inputs:targetPrims",     [str(lidar["prim_2d"])]),
            ]

        # ---------------- 3D PointCloud2 ----------------
        if rp_3d_path:
            create_nodes += [
                ("TFTime3D",   "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("TFLidar3D",  "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ("Lidar3D",    "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
            ]
            connect += [
                ("Tick.outputs:tick",               "Lidar3D.inputs:execIn"),
                ("Ctx.outputs:context",             "Lidar3D.inputs:context"),
                ("Tick.outputs:tick",               "TFLidar3D.inputs:execIn"),
                ("Ctx.outputs:context",             "TFLidar3D.inputs:context"),
                ("TFTime3D.outputs:simulationTime", "TFLidar3D.inputs:timeStamp"),
            ]
            setvals += [
                ("Lidar3D.inputs:enabled",           True),
                ("Lidar3D.inputs:renderProductPath", rp_3d_path),
                ("Lidar3D.inputs:type",              "point_cloud"),
                ("Lidar3D.inputs:topicName",         topics["point_cloud"]),
                ("Lidar3D.inputs:frameId",           frames["base_scan_3D"]),
                ("Lidar3D.inputs:frameSkipCount",    0),
                ("TFLidar3D.inputs:parentPrim",      str(self.assets["body_prim"])),
                ("TFLidar3D.inputs:targetPrims",     [str(lidar["prim_3d"])]),
            ]

        # 그래프 생성/적용
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {keys.CREATE_NODES: create_nodes, keys.CONNECT: connect, keys.SET_VALUES: setvals},
        )
        og.Controller.evaluate_sync(graph_path)


