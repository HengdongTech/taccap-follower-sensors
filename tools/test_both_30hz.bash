#!/usr/bin/env bash
# End-to-end test. Always starts BOTH followers and tests every enabled continuous topic.
set -eo pipefail
pkg=taccap_follower_sensors
share=$(ros2 pkg prefix --share "$pkg")
source "$share/config/local-env.bash"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${TACCAP_TEST_DOMAIN:-$((45 + RANDOM % 45))}"
options=(--side both --rates --seconds 60 --fast-rect-width 200 --image-hz 60)
usage() { echo "Usage: ros2 run $pkg test_both_30hz [--omit-right-wrist | --wrists-only] [--seconds N] [--fast-rect-width N] [--right-wrist-uvc-bytes N] [--left-wrist-sdk]"; }
profile="44 continuous topics: both wrists, four fingertips, two IMUs, two motors"
mode=full
while (($#)); do
  case "$1" in
    --omit-right-wrist) [[ $mode == full ]] || { usage >&2; exit 2; }; mode=subset; profile="43 continuous topics: ONLY right wrist omitted, both grippers still active"; options+=("$1"); shift ;;
    --wrists-only) [[ $mode == full ]] || { usage >&2; exit 2; }; mode=wrists; profile="16 continuous topics: both wrists, two IMUs, two motors; NO fingertips"; shift ;;
    --left-wrist-sdk) options+=("$1"); shift ;;
    --seconds|--fast-rect-width|--right-wrist-uvc-bytes) [[ ${2:-} =~ ^[0-9]+$ ]] || { usage >&2; exit 2; }; options+=("$1" "$2"); shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
if [[ $mode == wrists ]]; then options+=(--no-tactile); else options+=(--inference); fi
echo "Testing $profile; minimum=30.000 Hz per topic; ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
exec /usr/bin/python3 -u "$share/test/hardware_smoke.py" "${options[@]}"
