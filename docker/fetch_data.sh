#!/usr/bin/env bash
# Download the three IROS 2023 ablation recordings (pickle + near-camera AVI, ~101 MB total)
# from the authors' public Dropbox folder (linked in README.md) into ${1:-/data/IROS_ablation_data}.
set -euo pipefail
DEST="${1:-/data/IROS_ablation_data}"
BASE="https://www.dropbox.com/scl/fo/e6wd11pkvqhvo58qxs3a1"
RL="rlkey=s27g1csxyft34b1kew1h175nf&dl=1"
mkdir -p "${DEST}"
while read -r key name; do
    [ -z "${key}" ] && continue
    echo "[fetch] ${name}"
    curl -fsSL --retry 3 -o "${DEST}/${name}" "${BASE}/${key}/IROS_ablation_data/${name}?${RL}"
done <<'LIST'
ANLCSCw-JAwfqGQkJdFN7ik test_data-experiment0002.pickle
AMzz1T2uDn2QzrMEhIPFoLQ test_data-experiment0002_near_cam_color_image_raw.avi
AL3xEa2vsClJZOS39D6Dhh4 test_data-experiment0003.pickle
ABXbaTN9LYm6eUu-SM1YvTM test_data-experiment0003_near_cam_color_image_raw.avi
AA3q4W5lBOF3psmqXg0E5vw test_data-experiment0004.pickle
AIkl_6Lldw1Dkmi0PfU5q00 test_data-experiment0004_near_cam_color_image_raw.avi
LIST
ls -l "${DEST}"
