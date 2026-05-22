docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  timeout 120 ros2 topic echo /cmd_vel_out > /tmp/cmd_vel_out.log 2>&1"
