# Testing

Two levels of tests: unit tests that run anywhere in a second, and full
simulation runs of the whole system (Gazebo + Nav2 + delivery manager).

## 1. Unit tests

    python3 -m pytest test/

No ROS needed. 23 tests, all passing.

| File | What it checks |
|---|---|
| `test/test_delivery_queue.py` | Order parsing (text, `a -> b`, CSV, JSON) and rejection of bad input; unknown stations and pickup = dropoff are rejected; orders run first in, first out; full order lifecycle and delivery time; a failed order does not block the queue; orders added while one is running wait their turn; the manager wakes up when an order arrives; demo orders use real stations |
| `test/test_stations.py` | Every station is free space for the robot's footprint on the saved map; every station is reachable from every other one (the same rule the Nav2 planner uses); the robot spawns on the charging station |

## 2. Simulation tests

### Sprint 3 – multiple deliveries (`delivery.launch.py demo:=true`)

Scenario, the same in every run:

1. Start with the 3 demo orders from `config/orders.yaml`.
2. While order #1 is running, send a live order:
   `deliver returns dispatch "Spare battery"` → becomes order #4.
3. Send an invalid order: `deliver kitchen packing` → must be rejected.
4. Wait until the robot reports `Finished` and is back on the charger.
5. Check `deliver --status`, the notifier output and `~/.ros/delivery_log.csv`.

| Order | Route | Item | Time (s, simulated) |
|---|---|---|---|
| #1 | receiving → packing | Parts crate | 71 |
| #2 | packing → dispatch | Customer order #1042 | 73 |
| #3 | returns → receiving | Returned scanner | 99 |
| #4 (live) | returns → dispatch | Spare battery | 99 |

Times include driving from the previous position to the pickup station,
3 s loading, driving to the dropoff station and 3 s unloading.

| Run | ROS / Gazebo | Result |
|---|---|---|
| 1 (recorded for the video) | Lyrical / Jetty | ✅ 4/4 delivered, invalid order rejected, back at charging after 410 s |
| 2 (final code) | Lyrical / Jetty | ✅ 4/4 delivered, invalid order rejected, every event in notifier + CSV, `--status` correct, back at charging after 410 s |
| 3 (final code) | Jazzy / Harmonic | ✅ 4/4 delivered, invalid order rejected, every event in notifier + CSV, back at charging after 412 s |

Final position after returning home: about 0.15 m from the charging mark,
which matches Nav2's goal tolerance of 0.15 m.

### Sprint 2 – navigation between all stations (`navigation.launch.py` + `go_to`)

Route: charging → packing → dispatch → returns → receiving → charging.

| Run | Setup | Result |
|---|---|---|
| A | Lyrical, all processes on **1 CPU core** (slower than a typical VM) | ✅ 5/5 stations, no retries, ended 0.13 m from the charger mark |
| B | Jazzy | ✅ 5/5 stations, no retries |
| C | Lyrical, `localization:=amcl` | ✅ 5/5 stations; AMCL estimate within 0.1 m of the true pose |
| D | Lyrical, unmapped 0.6 m box placed on the planned path | ✅ robot drove around it and reached dispatch |

## 3. Problems found by testing (and fixed)

| Found | Fix |
|---|---|
| Robot did not move on a slow VM: 20 ms Nav2 timeout, collision monitor blocking on late scans, single-threaded Nav2 container | 500 ms timeout, collision monitor off by default, Nav2 servers as separate processes, lighter simulation |
| AMCL lost the robot on a slow VM | Exact simulator odometry by default; AMCL optional |
| Newer Nav2 waits for keepout-zone servers that never start | Keepout and speed zones turned off |
| Delivery manager started before Nav2: its first requests to Nav2 could get lost and the Nav2 helper waits forever | Own wait-for-Nav2 and send-goal with timeouts, reconnect and retry |
| Orders queued at start were announced before the notifier was listening | Startup orders are queued once the robot is ready |
| Lyrical removed `logger.warn()` | Use `logger.warning()` |

## 4. Demo video

`media/sprint3_demo.mp4` (56 s) is rendered from simulation run 1: the
recorded robot pose, Nav2's planned path, LiDAR points and every delivery
notification, played back top-down at 8× speed.
