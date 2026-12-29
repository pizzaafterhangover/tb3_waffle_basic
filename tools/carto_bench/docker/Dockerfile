FROM ros:lyrical-ros-base-resolute
COPY src /carto_ws/src
WORKDIR /carto_ws
RUN apt-get update && apt-get install -y ros-lyrical-cartographer-ros-msgs ros-lyrical-rosbag2-storage-mcap liblua5.2-dev sysstat \
 && rosdep update && rosdep install --from-paths src --ignore-src --rosdistro lyrical -y && rm -rf /var/lib/apt/lists/*
# Same build options as carto_ws/build.sh on the Pi; -j6 only affects build time.
RUN . /opt/ros/lyrical/setup.sh && MAKEFLAGS=-j6 colcon build --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DCMAKE_CXX_FLAGS=
