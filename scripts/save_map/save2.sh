docker exec dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  \"{filename: \\\"/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME\\\"}\""
