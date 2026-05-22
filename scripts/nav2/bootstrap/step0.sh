# 1. Cria o YAML
docker exec dev_nav2 bash -c "cat > /tmp/initialpose.yaml <<'EOF'
header:
  frame_id: map
pose:
  pose:
    position: {x: 0.0, y: 0.0, z: 0.0}
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0685]
EOF"

# 2. Publica
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \"\$(cat /tmp/initialpose.yaml)\" \
  > /tmp/initialpose_pub.log 2>&1"

sleep 6

# 3. Confirma AMCL aceitou
docker exec dev_nav2 grep "Setting pose" /tmp/nav2.log | tail -3

# 4. Confirma TF map->odom existe
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  timeout 4 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep 'Translation' | head -1"

# 5. Lifecycle 6/6 active agora destrava
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  for node in map_server amcl planner_server controller_server recoveries_server bt_navigator; do
    state=\$(timeout 3 ros2 lifecycle get /\$node 2>&1 | grep -oE 'active|inactive|unconfigured' | head -1)
    echo \"\$node: \$state\"
  done"
