# Log format

A log is a CSV file. The first word of each row says what it is. Order does not matter, except that `noise` and `init` describe the whole log. Lines that start with `#` are ignored.

Units: metres, seconds, radians. Time can start anywhere, but use the same clock everywhere.

| Row | Meaning |
|---|---|
| `noise,speed,turn,period,bias_walk` | Noise of one `input` sample: speed (m/s), turn rate (rad/s). `period`: time between samples (s). `bias_walk`: how fast the gyro error changes, (rad/s)² per second. |
| `init,t,x,y,heading,sigma_xy,sigma_heading,sigma_bias` | Where the robot starts, and how unsure that is. **Needed.** |
| `input,t,forward,left,turn` | The robot's own speed (m/s) and turn rate (rad/s), from wheels, DVL or gyro. **Needed.** |
| `xy,taken,arrived,x,y,sigma_x,sigma_y` | A position: GPS, UWB, AMCL, motion capture. |
| `polar,taken,arrived,range,bearing,sigma_r,sigma_b,px,py` | A fixed sensor at (px, py) sees the robot: USBL, ground radar. Bearing is in the world frame. |
| `landmark,taken,arrived,range,bearing,sigma_r,sigma_b,px,py` | The robot sees a known mark at (px, py). Bearing 0 is straight ahead, left is positive. |
| `truth,t,x,y` | The true position, if you have it. Without it no error can be calculated, but you still see how many readings look strange. |

**`taken` and `arrived` are the important part.** `taken` is when the sensor measured. `arrived` is when your computer got the result. If you only know one of them, write it twice and use `--delay` to try different delays.

Small example:

```
noise,0.05,0.02,0.1,1e-10
init,0,0,0,0,0.1,0.05,0.01
input,0.0,1.0,0,0
input,0.1,1.0,0,0
xy,0.1,0.35,0.11,0.02,0.1,0.1
truth,0.1,0.1,0
```

From a ROS 2 bag: `ros2 run latefuse_ros bag_to_log my_bag log.csv --odom /odom --fix /uwb/pose`
