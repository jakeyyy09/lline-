#!/bin/bash
# 소스 무결성 목록 생성 (커밋 전 실행). install_run80.sh 1단계가 이 목록으로 검증.
cd "$(dirname "$0")/../.." || exit 1
git ls-files --cached --others --exclude-standard -- tt02_run80_ws/src tools/install tools/analysis/self_filter_check.py tools/replay tools/logs tt02_run80_ws/install_run80.sh tt02_run80_ws/update_run80.sh tt02_run80_ws/VERSION | grep -v '__pycache__' | sort | xargs sha256sum > tt02_run80_ws/MANIFEST.sha256
echo "$(wc -l < tt02_run80_ws/MANIFEST.sha256) files -> tt02_run80_ws/MANIFEST.sha256"
