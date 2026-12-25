#!/bin/bash
# Local control when the robot or the 8769 tunnel is offline.
set -euo pipefail
endpoint=status
case "${1:-status}" in
    status) body='{}' ;;
    pause)  endpoint=power; body='{"enabled":false}' ;;
    resume) endpoint=power; body='{"enabled":true}' ;;
    *) echo "Usage: bash ops/model-power.sh [status|pause|resume]" >&2; exit 2 ;;
esac
curl --noproxy '*' --fail-with-body --silent --show-error --max-time 180 \
    -H 'Origin: http://127.0.0.1:8769' -H 'Content-Type: application/json' \
    --data "$body" "http://127.0.0.1:8771/models/$endpoint"
echo
