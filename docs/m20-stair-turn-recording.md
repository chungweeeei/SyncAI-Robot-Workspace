# M20 on stair landings: what to record

A recording procedure for one question: why the Lynx M20 passes close to the
inner handrail on a switchback's landings where the G23 does not. Delete this
file once the fix it leads to is in and its numbers are in
`src/syncai_controller/params/models/m20.yaml`.

## What is being measured, and why

Two things are suspected, and the controller log alone cannot tell them apart:

1. **The in-place turn overshoots.** Stair mode turns at `final_rotation_wz`
   (1.0 rad/s on the M20) and stops once the measured bearing is under
   `stair_turn_done_angle` (5°). On 2026-11-26 the controller log shows the
   turn hunting while the robot stood at the standoff before the south
   stair — `-38 / +20 / -15 / +17 / -17 / +19 …`, 17 swings in 18 s — so each
   turn ends 15–19° past its target. On a landing the turn is logged once and
   the robot walks on, so the leg across starts that far off its heading; on a
   U the overshoot always points at the inner side.
2. **The gait slides forward while it is commanded to stand** (the operator,
   2026-11-27; nothing in the repo measures it). Stair mode commands zero
   velocity at each landing corner (~2 s), for the policy switch before the
   stair (3 s plus any hunting) and after it.

What the fix needs as numbers:

| Number | From | Used for |
|---|---|---|
| Delay from a `cmd_vel` step to the body turning | test 2: `cmd_vel` against the gyro | how much of the overshoot is the gait's |
| Delay from the body turning to the pose showing it | test 2: gyro against `/tf` yaw | how much is the pose's age (expected 0.25–0.3 s) |
| Angle turned after the command goes to zero | test 2 | the lead the stair turn must stop with |
| Slide speed standing, per gait, with and without a zero command | test 1 | whether the corners need room for it |
| Translation of the centre during an in-place turn | test 2 | the same |
| Heading and position against the plan on each landing | test 3 | which of the two brings the body to the handrail |

## Before starting

- Nav session (`AUTO`), map `dp_1125`, the robot localized.
- Tests 1 and 2 need **3 × 3 m of clear, level floor** and nothing navigating:
  they publish on `cmd_vel` by hand, and a running goal would fight them.
- An operator at the robot with the vendor's remote for every test. Test 2 is
  open loop: nothing stops the turn but the command ending.
- All commands run inside the robot container, from the workspace root.

Record what was running, once, so the bags can be read later:

```bash
mkdir -p record/m20_stair_$(date +%m%d)
cd record/m20_stair_$(date +%m%d)
ros2 topic list -t > topics.txt
ros2 param dump /robot01/controller_server > controller_params.yaml
ros2 param dump /robot01/planner_server    > planner_params.yaml
git -C ~/robot_ws log -1 --format='%H %s' > revisions.txt
git -C ~/robot_ws/src/syncai_driver_manager log -1 --format='%H %s' >> revisions.txt
cd ~/robot_ws
```

`topics.txt` matters: if the vendor publishes its own motion state on a topic,
it is a better reference than the gyro and the next run should record it.

### The topics

One set for every test. `/IMU` is the vendor's IMU (absolute name, ~200 Hz):
its gyro is the body's yaw rate with no lidar or filter in the way, which is
what separates the gait's delay from the pose's.

```bash
BAG_TOPICS="/robot01/cmd_vel /robot01/odom /tf /tf_static /IMU \
  /robot01/pointlio/lio_odom /robot01/plan /robot01/plan_crossings \
  /robot01/local_plan"
```

Test 3 adds `/robot01/pointlio/body_cloud`: the scan in the body frame shows
the handrail's distance from the body directly, whatever the localizer says.

## Test 1: standing still (flat floor)

Whether the robot slides, in which gait, and whether a stream of zero commands
changes it. `driver_manager` stops forwarding after `cmd_timeout` (0.3 s)
without a command, so "no command" and "zero commanded at 20 Hz" (what stair
mode does) may not be the same thing to the gait.

Mark the floor at the front wheels before each run and measure the slide with
a tape afterwards: the odometry may not see a few centimetres.

```bash
ros2 bag record -o record/m20_stair_$(date +%m%d)/t1_stand $BAG_TOPICS
```

In a second shell, 20 s each, in this order:

| Run | Gait | Command |
|---|---|---|
| 1a | Basic (policy 0) | none |
| 1b | Basic (policy 0) | zeros at 20 Hz |
| 1c | Stairs (policy 1) | none |
| 1d | Stairs (policy 1) | zeros at 20 Hz |

```bash
# the gait
ros2 service call /robot01/set_policy_mode syncai_common/srv/SetPolicyMode "{mode: 1}"   # 0 = Basic
# zeros for 20 s
timeout 20 ros2 topic pub -r 20 /robot01/cmd_vel geometry_msgs/msg/Twist "{}"
```

Leave 5 s between runs and say each run's name aloud or note its start time:
the bag has nothing that names them. Write down the tape reading per run.

## Test 2: open-loop turns in place (flat floor)

A step of `wz` held for a fixed time, then zeros. Open loop on purpose: the
controller's own stop is what is under test, so it must not be in the loop.

```bash
ros2 bag record -o record/m20_stair_$(date +%m%d)/t2_turn $BAG_TOPICS
```

Each run: 3 s of zeros, the turn, 4 s of zeros. In the Stairs gait first
(policy 1), then the same four in Basic (policy 0):

| Run | `angular.z` | Held for | Expected turn |
|---|---|---|---|
| 2a | +1.0 | 1.5 s | ~85° left |
| 2b | −1.0 | 1.5 s | ~85° right |
| 2c | +0.65 | 2.4 s | ~90° left |
| 2d | −0.65 | 2.4 s | ~90° right |

```bash
turn() {  # turn <wz> <seconds>
  timeout 3 ros2 topic pub -r 20 /robot01/cmd_vel geometry_msgs/msg/Twist "{}"
  timeout "$2" ros2 topic pub -r 20 /robot01/cmd_vel geometry_msgs/msg/Twist \
    "{angular: {z: $1}}"
  timeout 4 ros2 topic pub -r 20 /robot01/cmd_vel geometry_msgs/msg/Twist "{}"
}
turn 1.0 1.5
```

`ros2 topic pub` takes a moment to match its subscriber, so the held time is
not exact; the bag's `cmd_vel` stamps are what the analysis reads.

Mark the floor under the body's centre before each run and note how far the
centre ended from the mark, and in which direction relative to the nose at the
start.

## Test 3: the south switchback, down then up

The stair the problem was seen on: 2F (1.35, −15.45, 4.70) ↔ 1F
(0.25, −16.45, −0.71), the goals of the 2026-11-26 runs.

```bash
ros2 bag record -o record/m20_stair_$(date +%m%d)/t3_south_down \
  $BAG_TOPICS /robot01/pointlio/body_cloud
```

One bag per direction (`t3_south_down`, `t3_south_up`), started before the
goal is sent and stopped after "Reached the goal". Two descents if time
allows: the 2026-11-26 runs differed from one to the next.

While it runs, the operator notes per landing (three landings, the last one
going down is the one nearest 1F):

- where the body came closest to the inner handrail or its end post, and
  roughly how close;
- at which step: coming off the flight, during the first turn, crossing the
  landing, during the second turn, or going onto the next flight;
- whether the robot visibly slid forward while it stood to turn.

A phone video of the last landing from the 1F side, if someone is free to hold
it, settles the "which step" question better than notes.

## Afterwards

Copy off, before the next session rotates the logs:

```bash
D=record/m20_stair_$(date +%m%d)
cp -r log/stack/robot01/controller $D/log_controller
cp -r log/stack/robot01/planner    $D/log_planner
```

Hand over the whole `record/m20_stair_<mmdd>/` directory: the four bags
(`t1_stand`, `t2_turn`, `t3_south_down`, `t3_south_up`), the two parameter
dumps, `topics.txt`, `revisions.txt`, the two log directories, and the notes
(tape readings for tests 1 and 2, the per-landing notes for test 3).

If time is short, the order of value is test 3 down, test 2 in the Stairs
gait, test 1c / 1d, then the rest.
