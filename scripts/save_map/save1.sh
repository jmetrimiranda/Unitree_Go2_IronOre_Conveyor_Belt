docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 service call /slam_toolbox/save_map \
  slam_toolbox/srv/SaveMap \
  \"{name: {data: \\\"/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME\\\"}}\""
