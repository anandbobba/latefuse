# latefuse

[![tests](https://github.com/anandbobba/latefuse/actions/workflows/ci.yml/badge.svg)](https://github.com/anandbobba/latefuse/actions/workflows/ci.yml)

**Your robot is lost. It just doesn't know it yet.**

Sensor readings arrive late. Some are wrong. Some never show up. Most filters are only tested on good days, so latefuse gives them a bad one: it takes a log from your robot, replays it through 8 filters, adds as much trouble as you like, and prints who still knows the position.

**[Try it in your browser](https://anandbobba.github.io/latefuse/)** (nothing to install, your file is not uploaded)

![True path, plain filter and latefuse](results/paths.png)

## What is inside

- **A filter** (C++17, headers only, no libraries) that rewinds for late readings, softens wrong ones and restarts when it is lost
- **A command line tool** that compares 8 filters on your log and can add delay, wrong readings and lost readings
- **A ROS 2 package**: the filter, a *fault node* that makes any position sensor worse on purpose, and a bag converter that keeps the real delays
- **Tests on 5 real robots** and thousands of simulated runs, with the cases where it fails

## Quick start

```
git clone https://github.com/anandbobba/latefuse && cd latefuse
cmake -S . -B build && cmake --build build
./build/latefuse simulate --out log.csv
./build/latefuse compare log.csv --delay 3 --wrong 0.1 --wrong-size 50 --lost 0.2
```

With your own ROS 2 bag:

```
ros2 run latefuse_ros bag_to_log my_bag log.csv --odom /odom --fix /uwb/pose --truth /mocap/pose
./build/latefuse compare log.csv
```

No ROS? Write the [CSV format](docs/LOG_FORMAT.md) yourself. No true position? You still see how many readings look strange to each filter.

## The three ideas

| Problem | Common answer | latefuse |
|---|---|---|
| Reading is **late** | Use it as if it was new, or throw it away | **Rewind**: use it at the time it was taken, then calculate everything after it again |
| Reading looks **wrong** | Trust it, or throw it away (a "gate") | **Soften**: let it pull only a little |
| **All** readings look wrong | Nothing | **Restart**: after 12 in a row, the filter is the problem, so search again |

A late reading gives exactly the same answer as one that was on time. [A test checks this](tests/tests.cpp), also when the filter restarts.

Or in one line: if one reading disagrees with you, the reading is wrong. If twelve in a row disagree with you, it's you.

None of these ideas is new. I wanted to know how much each one really helps, alone and together.

## Results: real robots

Five real robots (wheels and camera) from the [UTIAS MR.CLAM dataset 1](https://asrl.utias.utoronto.ca/datasets/mrclam/), with the true position from motion capture. Position error (RMSE) in metres:

| | Robot 1 | Robot 2 | Robot 3 | Robot 4 | Robot 5 |
|---|---|---|---|---|---|
| **Data as recorded** | | | | | |
| plain | 0.124 | 0.127 | 0.150 | 0.182 | 0.158 |
| gate | 3.046 | 0.444 | **0.140** | 0.658 | 0.203 |
| latefuse | **0.122** | **0.125** | 0.147 | **0.181** | **0.134** |
| **+ 0.5 s late, 10% wrong, 20% lost** | | | | | |
| plain | 0.201 | 0.195 | 0.197 | 0.248 | 0.218 |
| gate | 3.446 | 2.692 | 0.190 | 1.493 | 0.198 |
| latefuse | **0.123** | **0.126** | **0.148** | **0.183** | **0.135** |

![Real robots](results/real.png)

**Is the gate always bad? No.** It depends on your noise settings. I repeated the clean test with 6 different settings on 5 robots. The gate was worse than 0.3 m in 11 of 30 cases (up to 4.1 m) and fine in the others. Softening stayed between 0.12 and 0.20 m in all 30. So the gain is that you do not need perfect settings. ([noise.csv](results/noise.csv))

**A map mistake in the dataset.** In dataset 1 the labels of landmarks 11 and 17 look swapped: 94% and 96% of their readings fit the place of the other one. ([landmark-graph-slam](https://github.com/mixalishalkiadakis/landmark-graph-slam) found the same swap before I did.) The tables above use the corrected labels. The right picture shows the uncorrected ones. There latefuse is better than plain on all 5 robots, but the gate is better than latefuse on 3 of 5.

These robots are slow (under 0.1 m/s), so delay alone does not hurt them much. Fast robots suffer more, as the simulation shows.

## Results: simulation

Middle value of 500 runs. "Honesty" is the normalised NEES: about 1 is good, much more means the filter is far too sure of itself.

| Filter | Underwater robot (m) | Honesty | Drone (m) | Honesty |
|---|---|---|---|---|
| plain | 7.70 | 533 | 23.9 | 62 |
| gate | 4.87 | 57 | 5.91 | 6.0 |
| rewind | 7.48 | 526 | 29.0 | 38 |
| rewind + gate | 0.43 | 0.88 | **4.38** | 0.62 |
| **latefuse** (rewind + soften + restart) | **0.42** | 0.85 | 4.45 | 0.63 |

Underwater robot: position by sound (USBL) from a ship, 3 s extra delay, 10% echoes, 20% lost. Drone: followed by radar and camera from the ground, 0.25 s extra delay, 5% wrong, 20% lost.

![Error and delay](results/delay.png)
![Error and wrong readings](results/wrong.png)

**One fix alone can make things worse.** With long delays the gate is worse than the plain filter: good readings look wrong because they are old, so it throws them away. Fix the time first, then judge the reading.

**Starting in the wrong place** (underwater robot, 500 runs, back under 5 m within 15 minutes):

| Start error | rewind + gate | rewind + soften | latefuse |
|---|---|---|---|
| 20 m | 76% | 100% | 100%, 28 s |
| 50 m | 0% | 94% | 100%, 83 s |
| 100 m | 0% | 56% | 100%, 83 s |
| 200 m | 0% | 0% | 100%, 88 s |
| 500 m | 0% | 0% | 100%, 108 s |

## Where it does not help

- **Very many wrong readings for the drone** (40%): the gate is better, 7.4 m against 9.2 m.
- **A wrong map or a sensor that is always wrong in the same way.** No filter here can know that. latefuse will follow it.
- **Landmarks only:** the restart needs a reading that gives the full position (GPS, UWB, USBL, AMCL). One landmark is not enough.
- **After a wrong start** it needs about 12 readings to be sure. In that time the plain filter is faster.
- **Wrong time stamps.** Rewind needs to know when a reading was taken. Clocks must be synchronised.
- Robots on a plane only (plus the 3D drone example). No roll, pitch or depth.
- The ROS 2 nodes are tested with a simulated robot, not on a real one yet.

## ROS 2

Tested on Humble and Jazzy in [CI](.github/workflows/ci.yml).

```
colcon build --base-paths ros2
ros2 launch latefuse_ros filter_with_faults.launch.py odom:=/odom fix:=/uwb/pose delay:=0.5 wrong:=0.1
```

The fault node also works alone, in front of **any** localisation node, for example robot_localization:

```
ros2 run latefuse_ros fault_node --ros-args -r fix_in:=/uwb/pose -r fix_out:=/uwb/pose_bad -p delay:=0.5
ros2 param set /latefuse_faults wrong 0.2
```

## Use the filter in your C++ code

```cpp
#include "latefuse/models.hpp"
using namespace latefuse;

PlanarModel model;                 // set your noise sizes here
LateFilter<PlanarModel> filter(model, t0, start, start_covariance, {}, Options{});
filter.input(t, {speed, 0, turn_rate});
filter.measurement({taken_at, PlanarModel::Kind::XY, x, y, sigma, sigma}, arrived_at);
auto now = filter.at(t);           // now.x = x, y, heading, gyro bias
```

Cost on a laptop: about 3 microseconds of calculation per second of underwater mission, 17 for the drone. Not measured on a small computer yet.

## Run all tests again

```
ctest --test-dir build --output-on-failure
./build/bench results 500
python tools/real_test.py data/MRCLAM1/MRCLAM_Dataset1 build/latefuse   # download the dataset first
python plot.py
```

Settings (such as "restart after 12") were chosen on other random seeds than the ones in the tables. The noise settings for the real robots were chosen by looking at robot 1 only. The rule that a landmark alone cannot restart the filter was added after the first test on the real data.

On Windows with MinGW add `-G Ninja` or `-G "MinGW Makefiles"` to the first cmake command.

## Related work

- [robot_localization](https://docs.ros.org/en/rolling/p/robot_localization/) (ROS): a full 3D filter for real robots. It can also go back in time for late data and reject strange readings. Use it on your robot; use latefuse to test what happens when the data gets bad.
- [Stone Soup](https://stonesoup.readthedocs.io/en/latest/auto_examples/example_simple_oosm.html) (Python): tracking library with examples for out-of-order measurements.
- Dataset: K. Leung, Y. Halpern, T. Barfoot, H. Liu, "The UTIAS Multi-Robot Cooperative Localization and Mapping Dataset", IJRR 30(8), 2011. Not included here.

## License

MIT. Made by [Anand Bobba](https://github.com/anandbobba). [Contributions](CONTRIBUTING.md) are welcome, most of all logs where the position goes wrong.
