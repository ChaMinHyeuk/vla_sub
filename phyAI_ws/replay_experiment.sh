#!/bin/bash
# ============================================================
#  [3] 재현실험용 데이터 재생 (Replay for Experiment)
#  목적: 저장된 bag을 재생해서 오프라인 분석 또는 정책 재평가
#  사용법:
#    ./replay_experiment.sh <bag_디렉토리_경로> [재생속도]
#    예) ./replay_experiment.sh ~/ros2_bags/training_20260330_120000 1.0
#
#  재생 시 활성화되는 토픽:
#    - 센서 데이터 전체 재생
#    - /tf, /tf_static 재생 (시뮬 포즈 복원)
#    - /cmd_vel 재생 (실제 명령 확인)
#    - 시스템 메시지 재생 (플랜/상태)
#  ※ 재생 중 /clock 퍼블리시 (use_sim_time=true 환경 가정)
# ============================================================

set -e

BAG_PATH="${1:-}"
RATE="${2:-1.0}"

if [[ -z "${BAG_PATH}" ]]; then
  echo "[ERROR] bag 경로를 인자로 전달하세요."
  echo "  사용법: $0 <bag_경로> [재생속도]"
  echo "  예시:   $0 ~/ros2_bags/training_20260330_120000 1.0"
  exit 1
fi

if [[ ! -d "${BAG_PATH}" ]]; then
  echo "[ERROR] 해당 경로를 찾을 수 없습니다: ${BAG_PATH}"
  exit 1
fi

source /opt/ros/humble/setup.bash
source /home/cmh/projects/SpotATS_ws~/phyAI_ws/install/setup.bash

echo "=================================================="
echo "[재현실험용 rosbag 재생 시작]"
echo "Bag 경로: ${BAG_PATH}"
echo "재생속도: x${RATE}"
echo "=================================================="

# bag 내 토픽 목록 미리 출력
echo "[INFO] bag 내 포함된 토픽 목록:"
ros2 bag info "${BAG_PATH}" | grep "Topic:"
echo "--------------------------------------------------"

# 재생 (clock도 함께 퍼블리시해서 use_sim_time 노드와 동기)
ros2 bag play "${BAG_PATH}" \
  --rate "${RATE}" \
  --clock \
  --read-ahead-queue-size 1000

echo "[완료] 재생이 끝났습니다."
