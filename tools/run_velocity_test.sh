#!/usr/bin/env bash
# Run from the frozen raised-speed bundle. No Agent starts in this container.
set -eo pipefail
script="$(readlink -f -- "${BASH_SOURCE[0]}")"
bundle="$(cd -- "$(dirname -- "$script")/.." && pwd)"
mode="${1:-plan}"
if [[ $mode == --timeout-plan ]]; then
    shift
    exec python3 "$bundle/tools/amr_rx_timeout_test.py" "$@"
fi
if [[ $mode != --execute && $mode != --readonly && $mode != --timeout ]]; then
    exec python3 "$bundle/tools/amr_velocity_test.py" "$@"
fi
shift
[[ -f "$bundle/manifest.json" ]] || { echo '缺少配套架空固件manifest.json' >&2; exit 2; }
records="$bundle/records"
mkdir -p "$records"
tty_flags=()
if [[ $mode == --execute || $mode == --timeout ]]; then
    if [[ $mode == --timeout ]]; then program=amr_rx_timeout_test.py; else program=amr_velocity_test.py; fi
    parameters=(--execute --manifest /case/manifest.json)
    tty_flags=(-it)
else
    program=amr_debug_monitor.py
    build_id="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["build_id"])' "$bundle/manifest.json")"
    parameters=(--build-id "$build_id" --seconds 70)
fi
name="${mode#--}-$(date +%Y%m%d-%H%M%S)-$$.jsonl"
exec docker run --rm "${tty_flags[@]}" --name amr_velocity_test --network host --read-only --cap-drop ALL \
    --security-opt no-new-privileges --user "$(id -u):$(id -g)" \
    --tmpfs /tmp:rw,mode=1777,size=64m -e ROS_DOMAIN_ID=0 \
    --mount "type=bind,src=$bundle,dst=/case,readonly" \
    --mount "type=bind,src=$records,dst=/records" \
    --entrypoint /bin/bash "${AMR_DEBUG_IMAGE:-amr-debug:0.4.1}" \
    -c 'exec python3 "$@"' bash "/case/tools/$program" "${parameters[@]}" --out "/records/$name" "$@"
