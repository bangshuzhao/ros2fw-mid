#!/usr/bin/env bash
# Run in a shell with the ROS 2 workspace sourced. No drivers are started here.
set -euo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ $# -lt 2 || $# -gt 3 ]]; then
    echo "Usage: $0 {imu|astra} NEW_BAG_DIRECTORY [ASTRA_CAMERA_INFO_TOPIC]" >&2
    exit 2
fi
profile=$1
out=$2
info=${3:-/camera/color/camera_info}
case $profile in
    imu) topics=(/cx/lslidar_point_cloud /imu/data_raw) ;;
    astra) topics=(/cx/lslidar_point_cloud /camera/color/image_raw "$info") ;;
    *) echo "Unknown profile: $profile" >&2; exit 2 ;;
esac
if [[ -e "$out" || -L "$out" ]]; then
    echo "Output already exists: $out. Choose a new name." >&2
    exit 2
fi
for topic in "${topics[@]}"; do
    printf 'Checking actual message on %s ... ' "$topic"
    if ! timeout 8s ros2 topic echo --once --field header --qos-reliability best_effort "$topic" >/dev/null; then
        printf '\nNo message received on %s. Not recording. Check its driver, ROS domain, and topic name.\n' "$topic" >&2
        exit 1
    fi
    echo 'OK'
done
# On Ctrl+C let rosbag close the database, then audit it even if it exited with 130.
trap ':' INT
if ros2 bag record -s sqlite3 -o "$out" "${topics[@]}"; then
    record_status=0
else
    record_status=$?
fi
trap - INT
/usr/bin/python3 "$here/audit_field_bags.py" --profile "$profile" --camera-info "$info" "$out"
if [[ $record_status -ne 0 && $record_status -ne 130 ]]; then
    exit "$record_status"
fi
