```
cd LiDAR_OCC
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Now run the sender launch files
```
ros2 launch pcstream_sender.launch.py dest_host:= # wireguard ip address of the client
```