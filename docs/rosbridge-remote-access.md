# Remote operator access

The standard UI launch binds rosbridge to `127.0.0.1:9090`. Use an SSH account
authorized for operator access and forward the local browser connections to
the robot's loopback interface:

```sh
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:5050:127.0.0.1:5050 \
  -L 127.0.0.1:9090:127.0.0.1:9090 operator@robot-host
```

Open `http://127.0.0.1:5050` and set the rosbridge host to `127.0.0.1` and
port to `9090` in the UI connection settings. Keep the SSH session open.
For the optional camera stream, add a separate local forward for port 8080
when that service is available.

An isolated trusted network can explicitly opt in to a wider bind with
`ros2 launch openamr_ui_bringup ui.launch.py bridge_address:=<trusted-interface-ip>`.
The bridge protocol still has no per-client authentication. SSH authenticates
the tunnel user and the topic/service allowlist still applies. The Flask and
camera listeners have their own bind and access settings.
