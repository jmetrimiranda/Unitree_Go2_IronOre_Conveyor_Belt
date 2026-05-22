docker exec dev_nav2 bash -c "pkill -9 -f \
  'voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null; sleep 3"

# Driver SEMPRE SIGTERM + esperar 60s (sessao WebRTC no robo)
docker exec dev_nav2 bash -c "pkill -15 -f 'go2_driver' 2>/dev/null"
echo "Aguardando 60s pra sessao WebRTC expirar no robo..."
sleep 60
