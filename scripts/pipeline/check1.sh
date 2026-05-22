docker exec dev_nav2 bash -c "pkill -15 -f \
  'go2_driver|voxel_decoder|pointcloud_to_laser|slam_toolbox|static_transform' \
  2>/dev/null; sleep 5"
