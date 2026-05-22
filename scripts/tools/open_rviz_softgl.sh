docker exec -it dev_nav2 bash -c "source /env_ros2.sh && \
  export LIBGL_ALWAYS_SOFTWARE=1 && \
  rviz2"
