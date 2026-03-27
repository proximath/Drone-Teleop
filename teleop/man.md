#### Terminal 1: Jalankan Mavros

```sh
ros2 run mavros mavros_node --ros-args --param fcu_url:=udp://:14550@127.0.0.1:14551
```

#### Terminal 2: Jalankan Ardupilot SITL

```sh
sim_vehicle.py -v ArduCopter --console --map
```

#### Terminal 3: Jalankan QGroundControl

```sh
./QGroundControl-x86_64.AppImage
```


