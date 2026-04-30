#!/bin/bash
# ============================================================
#  [1] 학습용 데이터 수집 (Training Data Recording)
#  목적: 강화학습/모방학습 파이프라인에 필요한 센서 + 액션 데이터
#  포함 토픽:
#    - 카메라 RGB + Depth (관측)
#    - IMU / Odometry (상태 추정)
#    - 2D/3D 라이다 (환경 인식)
#    - 조인트 상태 (몸통 + ATS 자세)
#    - cmd_vel (Spot에 실제 들어간 속도 명령 = 레이블)
#    - 비전 컨텍스트 RAW (YOLO 감지 결과 + 거리)
# ============================================================

set -e

# 저장 경로: 날짜+시간 기반 자동 분류
STAMP=$(date +"%Y%m%d_%H%M%S")
BAG_DIR="${HOME}/ros2_bags/training_${STAMP}"

echo "=================================================="
echo "[학습용 rosbag 수집 시작]"
echo "저장 경로: ${BAG_DIR}"
echo "Ctrl+C 로 종료합니다."
echo "=================================================="

# ROS2 base + 워크스페이스 소스
source /opt/ros/humble/setup.bash
source /home/cmh/projects/SpotATS_ws~/phyAI_ws/install/setup.bash

ros2 bag record \
  --output "${BAG_DIR}" \
  --compression-mode file \
  --compression-format zstd \
  /yolo/image_raw \
  /depth \
  /imu \
  /odom \
  /scan \
  /point_cloud \
  /spot_joint_states \
  /ats_joint_states \
  /cmd_vel \
  /vision_context_raw \
  /tf \
  /tf_static

echo "[완료] 저장 경로: ${BAG_DIR}"
