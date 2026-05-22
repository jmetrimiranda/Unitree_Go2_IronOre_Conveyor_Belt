echo "=== Nav2 procs (esperado: ~11) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'nav2_|lifecycle_manager|map_server|amcl|controller_server|planner_server|recoveries_server|bt_navigator|waypoint_follower' | \
  grep -v ' Z' | grep -v grep | wc -l
