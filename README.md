# Local TF Publisher

This node converts GPS data (position, heading, velocity) into a local coordinate system and publishes them as TF transformations and topics.

[API](#api)
- [Subscriber](#subscriber)
- [Publisher](#publisher)
- [Services](#services)

[TF-Frames](#tf-frames)

## API


### Subscriber

| Topic | Message | Source Node |
|-------|---------|-------------|
|gps/fix|[NavSatFix](https://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/NavSatFix.html)| [GPS Driver](../../sensors/gps_driver/README.md) |
|gps/heading|[Float64](https://docs.ros.org/en/melodic/api/std_msgs/html/msg/Float64.html)|[GPS Driver](../../sensors/gps_driver/README.md) |
|gps/verlocity|[Float64](https://docs.ros.org/en/melodic/api/std_msgs/html/msg/Float64.html)| [GPS Driver](../../sensors/gps_driver/README.md) |


### Publisher

| Topic | Message |
|-------|---------|
|local/heading|[Float64](https://docs.ros.org/en/melodic/api/std_msgs/html/msg/Float64.html)|
|local/position|[PointStamped](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PointStamped.html)|

### Services

| Service | Type | Role |
|---------|------|------|
|get_map| [GetMap](../../messages/lanelet_map_srvs/README.md)| Client |


### TF-Frames

| Parent Frame | Child Frame | Description |
|--------------|-------------|--------------|
| `<namespace>/base_link` | `<namespace>/local/position` | Position in local coordinate system |
| `<namespace>/base_link` | `<namespace>/local/heading` | Vehicle orientation (heading) |
| `<namespace>/local/heading` | `<namespace>/local/velocity` |

### Static transforms

Two launch files publish the fixed vehicle frames with `tf2_ros static_transform_publisher`,
prefixed with the namespace. The distances are launch arguments, so they work for any vehicle:

```bash
ros2 launch local_tf_publisher static_tf_vehicle.launch.py namespace:=<ns> wheel_base:=2.94 front_bumper:=3.62 rear_bumper:=0.88
ros2 launch local_tf_publisher static_tf_vis.launch.py namespace:=<ns> wheel_base:=2.94 front_bumper:=3.62 rear_bumper:=0.88 half_track:=0.8
```

| Launch file | Frames (child of) |
|-------------|-------------------|
| `static_tf_vehicle.launch.py` | `path_integral` (`base_link`); `front_axle`, `front_bumper`, `back_bumper` (`local/position`) |
| `static_tf_vis.launch.py` | `vis/base` (`local/position`); `vis/front_axle`, `vis/rl`, `vis/rr`, `vis/rear_bumper` (`vis/base`); `vis/fl`, `vis/fr`, `vis/front_bumper` (`vis/front_axle`) |
