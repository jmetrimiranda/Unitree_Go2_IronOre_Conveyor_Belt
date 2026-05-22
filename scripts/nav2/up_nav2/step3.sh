echo "=== Lifecycle map_server e amcl ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  for node in map_server amcl; do
    state=\$(timeout 3 ros2 lifecycle get /\$node 2>&1 | grep -oE 'active|inactive|unconfigured' | head -1)
    echo \"\$node: \$state\"
  done"
