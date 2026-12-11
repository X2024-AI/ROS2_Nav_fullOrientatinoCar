#!/usr/bin/env bash
# Kill leftover test processes of the omnicar project (fake MCU, base nodes, launches).
# Lives in a file on purpose: a pattern written on the command line would match
# the shell that runs it. Only ROS executables are matched, never a shell, and
# the caller's own process tree is skipped.
NAMES='SchoolRobotCompePrac2/scripts|launch_check|e2e_test|run_launch_check|run_e2e_test|fake_mcu|serial_bridge|base_controller|twist_mux|robot_state_publisher|slam_toolbox|map_server|/amcl|controller_server|planner_server|behavior_server|bt_navigator|waypoint_follower|velocity_smoother|smoother_server|lifecycle_manager|particle_relay|launch_check|e2e_test|ros2 launch|rviz2'
EXE='python3|ros2|fake_mcu|serial_bridge|base_controller|odom_check|goto|patrol|seed_amcl|particle_relay|save_map|twist_mux|robot_state_publ|rviz2|map_server|map_saver|amcl|controller_server|planner_server|behavior_server|bt_navigator|waypoint_foll|velocity_smooth|smoother_server|lifecycle_manag|slam_toolbox|static_transfor|pointcloud_to_l|livox'

ancestors=" $$"
p=$PPID
while [ "$p" -gt 1 ] 2>/dev/null; do ancestors="$ancestors $p"; p="$(awk '{print $4}' /proc/$p/stat 2>/dev/null)"; [ -z "$p" ] && break; done

for pass in INT KILL; do
    for pid in $(pgrep -f "$NAMES"); do
        case "$ancestors" in *" $pid "*) continue ;; esac
        comm="$(cat /proc/$pid/comm 2>/dev/null)"
        case "$comm" in
            bash|sh|dash|zsh|pgrep|awk|cat|timeout) continue ;;
        esac
        echo "$comm" | grep -q -E "^($EXE)" || continue
        cmd="$(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null)"
        case "$cmd" in
            *omnicar*|*SchoolRobotCompePrac2*|*nav2*|*slam_toolbox*|*"ros2 launch"*|*livox*) kill -"$pass" "$pid" 2>/dev/null ;;
        esac
    done
    [ "$pass" = INT ] && sleep 2
done
echo "leftover test processes cleaned"
