#!/usr/bin/env bash
# 실행기(single/multi) x 영상 처리 부하 조합별로 장애물 정지 지연 시간을 측정한다.
# 사용법: source install/setup.bash 후
#   ./scripts/run_latency_matrix.sh [결과 CSV 경로] [회차 수]
set -euo pipefail

OUT=${1:-latency_results.csv}
TRIALS=${2:-50}
LOADS=(0 20 50 80)

rm -f "$OUT"
for load in "${LOADS[@]}"; do
  for exec in single multi; do
    echo "=== executor=$exec extra_processing_ms=$load"
    ros2 launch ros2_term_project latency_benchmark.launch.py \
      executor:=$exec extra_processing_ms:=$load trials:=$TRIALS \
      label:="${exec}_load${load}" summary_csv:="$(realpath -m "$OUT")" \
      | grep --line-buffered '결과' || true
  done
done

echo
column -s, -t < "$OUT"
