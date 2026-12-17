First build the setup
```
cd LiDAR_OCC
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Now run the sender launch file
```
ros2 launch pcstream_sender sender.launch.py dest_host:= # wireguard ip address of the client
```

P.S
We can change the topic name which is to be sent in the sender.yaml file. Same goes for the port and ip.
```
cd LiDAR_OCC/src/sender/pcstream_sender/config/
```
After changing anything in the yaml file, please rebuild the packaage and source install folder again.

Now the receiver launch file
```
ros2 launch pcstream_receiver receiver.launch.py 
```
if port has to be changed then add another parameter when launching the launch file of the receiver.
```
ros2 launch pcstream_receiver receiver.launch.py port_a:= ... port_b:=...
```
