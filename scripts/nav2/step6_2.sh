docker exec dev_nav2 bash -c "ps -eo pid,stat,cmd | grep slam_toolbox | grep -v ' Z' | grep -v grep || echo MORTO"
