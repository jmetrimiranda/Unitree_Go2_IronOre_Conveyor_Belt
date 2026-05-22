echo "=== 1. Driver validado? ==="
docker exec dev_nav2 grep -E "validated and ready|Failed to complete" /tmp/pipeline.log | tail -5

echo ""
echo "=== 2. Processos rodando (esperado: 10 = 5 pares) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep


echo ""
echo "=== 3. /scan Hz (esperado 7.0-7.6) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /scan sensor_msgs/msg/LaserScan 15 2>&1 | grep '/scan:'"

echo ""
echo "=== 4. /point_cloud2 Hz (esperado 7.5-7.7) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /point_cloud2 sensor_msgs/msg/PointCloud2 10 2>&1 | grep '/point_cloud2:'"

echo ""
echo "=== 5. /odom Hz (esperado ~18) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && python3 /tmp/hz_measure.py /odom nav_msgs/msg/Odometry 10 2>&1 | grep '/odom:'"

echo ""
echo "=== 6. TF map->odom (X,Y proximos de 0) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep 'Translation' | head -2"

echo ""
echo "=== 7. Drops sanity filter (esperado: 0) ==="
docker exec dev_nav2 grep -c "Dropping frame" /tmp/pipeline.log

echo ""
echo "=== 8. Concurrency no slicer (esperado: concurrency_level:=4) ==="
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep 'pointcloud_to_laserscan' | grep 'concurrency_level' | \
  grep -v ' Z' | grep -v grep

echo ""
echo "=== 9. frame_id do /scan (esperado: base_link) ==="
docker exec dev_nav2 bash -c "source /env_ros2.sh && timeout 5 ros2 topic echo /scan sensor_msgs/msg/LaserScan 2>&1 | grep -m1 'frame_id'"
