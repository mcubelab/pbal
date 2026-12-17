#!/usr/bin/env bash
# Headless replication of the IROS 2023 ablation (Table I): for each recorded trial the
# factor-graph contact estimator is replayed from the pickle/AVI recording (ros_manager
# load mode, no ROS master, no robot) with live vision (K+V) and without it (K only),
# and compared with the fast vision heuristic (V only). Prints RMSE in cm next to the paper's
# values, then "[demo] RESULT: PASS|FAIL".
# Env: PBAL_DATA [/data/IROS_ablation_data]  DEMO_TRIALS ["wall_pivot triangle_pivot object_corner"]
#      DEMO_LOG_DIR [mktemp -d]  PBAL_SEED [0] (seed of the vision shape prior; "none" = unseeded)
set -u
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
TRIALS="${DEMO_TRIALS:-wall_pivot triangle_pivot object_corner}"
LOG_DIR="${DEMO_LOG_DIR:-$(mktemp -d)}"
mkdir -p "${LOG_DIR}"

declare -A PAPER=(
  [wall_pivot]="3.28 1.68 1.66"
  [triangle_pivot]="0.74 0.62 1.00"
  [object_corner]="0.38 0.53 0.34"
)

status=0
printf '%-16s %22s %22s %22s\n' "trial" "V only (ours/paper)" "K+V (ours/paper)" "K only (ours/paper)" > "${LOG_DIR}/table.txt"
for t in ${TRIALS}; do
  echo "[demo] running ${t} ..."
  start=$(date +%s)
  python3 "${SCRIPT_DIR}/run_ablation.py" "${t}" > "${LOG_DIR}/${t}.log" 2>&1
  rc=$?
  echo "[demo] ${t}: exit ${rc}, $(( $(date +%s) - start )) s (log ${LOG_DIR}/${t}.log)"
  v=$(awk '/^RMSE_fast_vision:/{print $2*100}' "${LOG_DIR}/${t}.log")
  kv=$(awk '/^RMSE_est_with_vision:/{print $2*100}' "${LOG_DIR}/${t}.log")
  k=$(awk '/^RMSE_est_no_vision:/{print $2*100}' "${LOG_DIR}/${t}.log")
  read -r pv pkv pk <<< "${PAPER[$t]}"
  if [[ ${rc} -ne 0 || -z "${v}" || -z "${kv}" || -z "${k}" || "${v}${kv}${k}" == *nan* ]]; then
    tail -n 20 "${LOG_DIR}/${t}.log"
    status=1
  fi
  printf '%-16s %10s / %-9s %10s / %-9s %10s / %-9s\n' "${t}" "${v:-?}" "${pv}" "${kv:-?}" "${pkv}" "${k:-?}" "${pk}" >> "${LOG_DIR}/table.txt"
done
echo "[demo] RMSE of contact-vertex estimates [cm]:"
cat "${LOG_DIR}/table.txt"
if [[ ${status} -eq 0 ]]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit ${status}
