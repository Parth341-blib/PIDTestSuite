# Hand-push odom check and SKIP button

If the odom pod is loose, lifted or unplugged, every tuning result is wrong. This check finds that in under a minute.

## Run the check

1. In the tuning menu, tap **7. PUSH CHECK**. The drive motors go loose.
2. The screen says **PUSH FORWARD**. Push the robot forward until it says **PUSH BACK** (about 1 ft), then push it back the same way. Keep all wheels on the floor and do not hit anything.
3. Read the big words:

| Brain screen | Meaning |
| --- | --- |
| **POD INTACT** (green) | The pod counted all the way, both ways. Go and tune |
| **POD SKIPPING** (red) | The pod did not follow the drive wheels. The controller says how, see below |
| **WHEELS STUCK** (red) | The pod rolls but the drive wheels do not. All wheels on the floor, drive gears connected |
| **MOTOR UNPLUGGED** (red) | Not a pod problem. Check the drive motor cables and port numbers |

With POD SKIPPING, the controller screen shows what the pod did:

| Controller | What to check |
| --- | --- |
| POD STUCK | Pod touches the floor, wheel and shaft turn, screws are tight |
| POD BACKWARDS | Sign of the rotation sensor port in `drive.cpp` |
| POD TOO LOW | Pod slips, or the wheel size or drive rpm in `drive.cpp` is wrong |
| POD TOO HIGH | Drive wheels slip, or the wheel size or drive rpm is wrong |
| POD UNPLUGGED | Rotation sensor cable and port number |

A problem stays on the screen even if the pod starts working again, because a pod that cuts out now and then also ruins tuning. After a fix, tap **RESTART** (X). Tap **DONE** (A) to leave. Results are added to `/usd/push_check.csv`.

## SKIP during any test

**SKIP** (X on the controller) shows while the robot drives or turns, and on the READY screens before it moves. It works in lateral tuning, angular tuning, IMU validation and combined validation. It stops the robot, leaves that run out of the results and opens the check above. Afterwards the robot waits for **READY** and never starts by itself.

- **Tuning:** if more than half of a round is skipped, the tuner will not call the PID finished by itself. You can still pick **LOOKS GOOD**. If a whole round is skipped, it closes and keeps the PID you started with.
- **IMU validation:** a skipped test shows as "SKIPPED", not as "FAIL". If you skip a re-run, the earlier result stays.
- **Combined validation:** averages use only the tests that ran.

## Limits

- It tests the vertical pod only. Sideways pushes do not turn the drive wheels, so there is nothing to compare with.
- The drive motors are the reference, so `drivetrain` in `drive.cpp` needs the right wheel size and rpm.

## How it decides

Every 2 inches it compares the pod with the middle value of the drive motors on each side. A pod that moves less than 20% as far as the wheels is reported at once. Other mismatches (below 80%, above 125%, wrong direction) need two in a row, so gear slop does not cause false alarms. The logic is in `include/pidtestsuite/odom_health.h` and its test runs on a computer:

```
g++ -std=c++17 -Iinclude tests/odom_health_test.cpp -o odom_health_test && ./odom_health_test
```
