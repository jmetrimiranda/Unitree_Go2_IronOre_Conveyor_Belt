# Confirmar 8 procs vivos (sem slam_toolbox)
docker exec dev_nav2 ps -eo pid,stat,cmd | \
  grep -E 'go2_driver|voxel_decoder|slam_toolbox|static_transform|pointcloud_to_laser' | \
  grep -v ' Z' | grep -v grep | wc -l
# Esperado: 8
