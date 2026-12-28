cd /tmp/claude-0/s/949470070452/scratchpad/real/port0; W=/home/user/lidar_slam/web; mkdir -p obj
F="-std=c++20 -O3 -march=native -ffp-contract=off -DNDEBUG -DSOPHUS_USE_BASIC_LOGGING -DSLAM_WEB_NO_MAIN -I$W/tbb_shim -I. -I../../wasm/inc"
ls rko_lio/core/*.cpp rko_lio/driver/{driver_config,offline_driver,point_cloud}.cpp $W/slam_web.cpp main.cpp | xargs -P 4 -I{} sh -c 'o=obj/$(basename {}).o; g++ '"$F"' -c {} -o $o' && g++ obj/*.o -o lio
