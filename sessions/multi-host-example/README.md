# multi-host-example

An example `live` session for a rig whose sensors sit on several hosts. Sensor
drivers stay yours: each host runs its own drivers and publishes into one ROS 2
graph, and LCTK runs on one machine that subscribes to everything. There is no
recording behind this session; it shows the shape and the setup.

```
roof host   (VLP-32C, 2 cameras)  ─┐
front host  (Falcon, 1 camera)    ─┼─ 1 GbE ─→  LCTK machine (detectors + joint solver)
                                   ┘
```

Run it with:

```bash
just solver_mode=constellation run multi-host-example
```

## 1. One ROS 2 graph

Every host uses the same domain and RMW:

```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

## 2. Compressed cameras

A raw 1920x1080 bgr8 image is 6 MB; at 30 Hz one camera alone fills 1 GbE. Cameras
on sensor hosts publish compressed (`image_transport` does this beside the raw
topic) and this session subscribes to `.../compressed` with `transport:
compressed`. `max_rate_hz: 10` bounds decoding on the LCTK machine: the board moves
slowly enough that 10 Hz loses nothing.

Point clouds cannot be compressed this way; a VLP-32C is about 8 MB/s and a Falcon
up to 30 MB/s, which is why the detectors run on the LCTK machine (running them on
sensor hosts is future work, #33).

## 3. DDS for large messages

Large messages are fragmented, and the default socket buffers drop fragments under
load, which shows up as point clouds that never arrive. A CycloneDDS profile on
every host:

```xml
<!-- cyclonedds.xml -->
<CycloneDDS>
  <Domain>
    <General>
      <Interfaces><NetworkInterface name="eth0"/></Interfaces>
      <MaxMessageSize>65500B</MaxMessageSize>
    </General>
    <Internal>
      <SocketReceiveBufferSize min="10MB"/>
    </Internal>
  </Domain>
</CycloneDDS>
```

```bash
export CYCLONEDDS_URI=file:///etc/cyclonedds.xml
```

Raise the kernel limit so that buffer can be granted (run as root on every host;
add it to `/etc/sysctl.d/` to keep it):

```bash
sysctl -w net.core.rmem_max=2147483647
sysctl -w net.core.rmem_default=10485760
```

## 4. Clocks

The joint solve estimates each sensor's clock offset, but only within its prior
(0.3 s), and it assumes stamps advance at the same rate. Sync every host to the
LCTK machine with chrony. On the LCTK machine (`/etc/chrony/chrony.conf`):

```
allow 192.168.1.0/24
local stratum 8
```

On each sensor host:

```
server 192.168.1.10 iburst
makestep 1.0 3
```

Sensors with PTP (a Robin-W, say) can keep it; mark nothing in the session, the
solve estimates every offset either way.

Check the result before calibrating. This listens to every sensor topic and fails
on stamps in the future, large latency or drifting latency, naming the topic:

```bash
ros2 run lctk_launch lctk_session check sessions/multi-host-example --stamps
```

## 5. Calibrate

Walk the board through the overlap of every sensor pair, slowly, on a curve rather
than a line, tilting it as you go. The solver re-solves every 10 s, publishes the
TF tree and writes `out/constellation/`.
