#!/bin/bash
# ============================================================
#  [2] 디버깅용 데이터 수집 (Debug Data Recording)
#  목적: 문제 상황 재현 및 시스템 상태 전체 캡처
#  포함 토픽:
#    - 모든 학습용 토픽 포함
#    - 전체 플랜/상태 메시지 (System1/2 간 통신)
#    - YOLO 감지 결과 원본 (DetectionArray)
#    - 비전 사람이 읽는 텍스트 컨텍스트
#    - 보고/결정 루프 메시지
#    - 스냅샷 이미지/정보 (운용자 보고용)
#    - replan 요청 메시지
# ============================================================

set -e

STAMP=$(date +"%Y%m%d_%H%M%S")
BAG_DIR="${HOME}/ros2_bags/debug_${STAMP}"

echo "=================================================="
echo "[디버깅용 rosbag 수집 시작]"
echo "저장 경로: ${BAG_DIR}"
echo "※ 전체 시스템 통신을 수집하므로 용량이 클 수 있습니다."
echo "Ctrl+C 로 종료합니다."
echo "=================================================="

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
  /yolo/tracking \
  /vision_context \
  /vision_context_raw \
  /ats_state \
  /system2/plan_cmd \
  /system2/report_context \
  /system2/snapshot/image \
  /system2/snapshot/info \
  /system2/user_command \
  /system1/report_decision \
  /system1/replan_request \
  /high_level_plan \
  /map \
  /tf \
  /tf_static \
  /camera_info

echo "[완료] 저장 경로: ${BAG_DIR}"
