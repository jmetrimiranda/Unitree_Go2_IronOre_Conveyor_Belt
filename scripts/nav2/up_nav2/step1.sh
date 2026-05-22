docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  ros2 launch /go2_webrtc_ws/launch/nav2_minimal.launch.py \
  map:=/go2_webrtc_ws/maps/$MAP_NAME/$MAP_NAME.yaml \
  > /tmp/nav2.log 2>&1"

echo "Aguardando 25s pra Nav2 ativar lifecycle..."
sleep 25
