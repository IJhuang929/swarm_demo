#!/usr/bin/env bash
# Interactive formation-switch menu (spec 4.3). Wraps send_formation_cmd.py,
# which publishes /formation_cmd; formation_node.cpp interpolates the new
# per-follower offsets over 4 seconds (INTERP_DURATION), not a snap.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

until rostopic list >/dev/null 2>&1; do sleep 1; done

while true; do
    echo ""
    echo "=== 隊形切換 (spec 4.3，4 秒內插，不會瞬間跳) ==="
    echo "1) V 字（預設）  MAV1(-1,-1) MAV2(-1,1)"
    echo "2) 並排          MAV1(0,-1.5) MAV2(0,1.5)"
    echo "3) 縱列          MAV1(-1,0) MAV2(-2,0)"
    echo "4) 自訂偏移量"
    echo "q) 離開選單（不影響已在跑的 roslaunch/leader_pose）"
    read -rp "選擇: " choice
    case "$choice" in
        1) rosrun flight_control send_formation_cmd.py -1 -1 -1 1 ;;
        2) rosrun flight_control send_formation_cmd.py 0 -1.5 0 1.5 ;;
        3) rosrun flight_control send_formation_cmd.py -1 0 -2 0 ;;
        4)
            read -rp "輸入 dx1 dy1 dx2 dy2（空白分隔）: " dx1 dy1 dx2 dy2
            rosrun flight_control send_formation_cmd.py "$dx1" "$dy1" "$dx2" "$dy2"
            ;;
        q) exit 0 ;;
        *) echo "無效選項，請重新輸入" ;;
    esac
done
