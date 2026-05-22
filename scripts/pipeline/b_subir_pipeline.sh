docker exec dev_nav2 bash -c "rm -f /tmp/pipeline.log"
docker exec -d dev_nav2 bash -c "source /env_ros2.sh && \
  export LD_LIBRARY_PATH=/opt/wasmtime/lib:\$LD_LIBRARY_PATH && \
  bash /go2_webrtc_ws/slam_pipeline_v2.sh cpp > /tmp/pipeline.log 2>&1"
echo "Aguardando 30s pro pipeline estabilizar..."
sleep 30
