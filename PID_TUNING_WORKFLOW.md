# Complete PID Tuning & Validation Workflow

## Overview
This document describes the comprehensive 4-step workflow for tuning and validating PID values on your VEX robot using the PID Test Suite.

---

## Reading the screens

The screens use few words, so you can read them from a few steps away.

- **Green** means good or go, **red** means bad or be careful, and **orange** means you have to do something.
- **Blue** marks the tuner's suggestion.
- **READY** (A) is always bottom right and **SKIP** (X) bottom left. "auto 10 s" between them means the robot starts by itself then.
- The row of dots is one dot per move: green or red when done, white while it runs, gray if it was skipped or is still to come.

Everything else the tools measure goes to the log files on the SD card.

## Before you start: Push Check

If the odom pod is loose or unplugged, every result is wrong. Tap **"PUSH"** in the menu and push the robot by hand to test it. [PUSH_CHECK.md](PUSH_CHECK.md) explains the messages.

The **SKIP** button (X) stops a test while the robot is moving, or skips it before it starts, and leaves it out of the results. PUSH_CHECK.md covers that too.

**"5. HEALTH CHECK"** in the menu shows the battery and drive motor temperatures.

---

## Step 1: IMU Validation ✓

**Purpose**: Check that the IMU (inertial sensor) is mounted well and reads correctly.

### What the test does:

| Test | What happens | Passes when |
|------|--------------|-------------|
| 1. Static drift | Robot sits still for 10 s | Heading drifts less than 0.5° |
| 2. Motor vibration | All drive motors run at full speed for 5 s while you hold or lift the robot | Heading drifts less than 1° |
| 3. Drive vibration | Robot drives 48" straight, then returns | Heading changes less than 2° |
| 4. Turn accuracy | Robot turns to 90°, 180°, 270° and 0° | Every turn ends within 5° |
| 5. 3x rotation | Robot spins three full turns and you line it up with a tape line again | IMU is within 12° of the tape line |

### How to run:
1. Put a straight **tape line** on a flat floor. Test 5 needs it.
2. Clear 6 feet ahead of the robot and room for it to spin.
3. From the **Tuning Menu**, tap **"IMU"** and follow the screen.
4. After each test you can run it again or go on. Results go to `/usd/imu_validation.csv`.

**⚠️ Safety:** hold or lift the robot for test 2. Tests 2 and 5 wait until you tap **READY** or press A. The first test, test 3 and test 4 start by themselves after 60 seconds.

### If a test fails:
- **Tests 1 to 3**: check that the IMU is level, firmly mounted and away from the motors
- **Test 4**: tune the angular PID first (Step 3), then run it again. This test compares the IMU with itself, so it checks your turning, not the IMU
- **Test 5**: line the robot up again carefully. If it still fails, check the IMU mount

### When to continue:
- Go on once tests 1, 2, 3 and 5 pass. Test 4 can wait until after Step 3.
- If the IMU is faulty, tuning will be unreliable

---

## Step 2: Lateral (Straight-Line) PID Tuning 📏

**Purpose**: Tune the kP and kD values for **lateral / straight-line movement**.

### What the test does:
- Runs the robot forward and backward at various distances (12", 24", 48", 72")
- Measures position accuracy (how far off the target it ends up)
- Auto-classifies behavior based on trajectory:
  - **Too far**: Robot moves past the target
  - **Short**: Robot stops short of the target
  - **Wobbles**: Robot wobbles around the target
  - **Slow**: Robot moves slowly, reaches target late
  - **Jerky**: Robot jerks abruptly
  - **Good**: Movement is smooth and accurate

### How to run:
1. From the **Tuning Menu**, tap **"DRIVE"**
2. Clear at least **80 inches** straight ahead of the robot. The longest drive is 72", and it can overshoot
3. Mark the starting spot with tape and point the robot straight ahead
4. Check the starting kP and kD on the input screen, then start. The robot runs up to **10 rounds** of 8 drives. Put it back on the tape mark after each drive
5. After each round, tap the button that best describes what you saw
6. The system will adjust kP and kD values based on your feedback
7. Repeat until you tap **"GOOD"**, which always ends tuning with the current values

### How to respond to observations:

| Button | What you saw | What the tuner changes |
|--------|--------------|------------------------|
| **TOO FAR** | Robot went past the target | Raises kD. Also lowers kP if the overshoot is large or keeps happening |
| **SHORT** | Robot stopped short | Raises kP. Also lowers kD a little if it keeps happening |
| **WOBBLES** | Robot wobbled around the target | Lowers kP and raises kD |
| **SLOW** | Robot was slow or timed out | Raises kP and lowers kD |
| **JERKY** | Robot jerked or snapped | Lowers kP and raises kD |
| **GOOD** | Smooth and accurate | Nothing. Tuning ends and keeps these values |
| **EXIT** | You want to stop | Puts back the values you started with |

The screen shows the round's average error, and the tuner's own reading as a colored button. A small arrow says if the error went down (green) or up (red) since the last round. If you don't tap anything for 15 seconds, the tuner uses its own reading of the round. Press X to accept that reading right away.

If no round is accepted after 10 rounds, the tuner finishes on the best values it tested.

### Final values:
When the test completes, you'll see:
```
DRIVE DONE          best error X.X"
    kP X.XX         kD X.XX
     Copy these into drive.cpp
```

**📝 IMPORTANT: Write down the final kP and kD values!** The brain forgets them when the program stops.

Example:
```
Lateral PID Final Values
kP = 3.45
kD = 10.20
```

### Expected ranges:
- **kP**: 1.0 to 8.0 (typical: 2.5 to 4.5)
- **kD**: 3.0 to 20.0 (typical: 8.0 to 12.0)

These are only a guide, and your robot may need values outside them. This project's own robot starts at kP 5.5 and kD 22.

---

## Step 3: Angular (Rotation) PID Tuning 🔄

**Purpose**: Tune the kP and kD values for **angular / rotation movement**.

### What the test does:
- Turns the robot to various angles (45°, 135°, 90°, 270°, 180°, 330°, then back to 0°)
- Measures heading accuracy (how far off the target angle it ends up)
- Auto-classifies rotation behavior:
  - **Too far**: Robot rotates past the target angle
  - **Short**: Robot doesn't rotate far enough
  - **Wobbles**: Robot wobbles back-and-forth during rotation
  - **Slow**: Rotation completes slowly
  - **Jerky**: Rotation is jerky/snappy
  - **Good**: Rotation is smooth and accurate

### How to run:
1. From the **Tuning Menu**, tap **"TURN"**
2. Clear a **4-foot square area** around the robot (it will rotate in place)
3. Check the starting kP and kD on the input screen, then start. The robot runs up to **10 rounds** of 7 turns
4. After each round, tap what you saw (same 7 buttons as lateral tuning)
5. The system adjusts kP and kD based on your feedback
6. Repeat until you tap **"GOOD"**, which always ends tuning with the current values

### How to respond to observations:

| Button | What you saw | What the tuner changes |
|--------|--------------|------------------------|
| **TOO FAR** | Turned past the target angle | Raises kD. Also lowers kP if the overshoot keeps happening |
| **SHORT** | Didn't turn far enough | Raises kP. Also lowers kD a little if it keeps happening |
| **WOBBLES** | Wobbled side to side | Lowers kP and raises kD |
| **SLOW** | Turn was slow or timed out | Raises kP and lowers kD |
| **JERKY** | Turn was jerky or snapped | Lowers kP and raises kD |
| **GOOD** | Smooth and accurate | Nothing. Tuning ends and keeps these values |
| **EXIT** | You want to stop | Puts back the values you started with |

The screen shows the round's average error, and the tuner's own reading as a colored button. A small arrow says if the error went down (green) or up (red) since the last round. If you don't tap anything for 15 seconds, the tuner uses its own reading of the round. Press X to accept that reading right away.

If no round is accepted after 10 rounds, the tuner finishes on the best values it tested.

Angular tuning doesn't take kD below 15, or below the kD you started with if that was lower.

### Final values:
When the test completes, you'll see:
```
TURN DONE           best error X.X°
    kP X.XX         kD X.XX
     Copy these into drive.cpp
```

**📝 IMPORTANT: Write down the final kP and kD values!** The brain forgets them when the program stops.

Example:
```
Angular PID Final Values
kP = 3.80
kD = 14.50
```

### Expected ranges:
- **kP**: 1.0 to 8.0 (typical: 3.0 to 5.0)
- **kD**: 5.0 to 25.0 (typical: 12.0 to 18.0)

These are only a guide, and your robot may need values outside them.

---

## Step 4: Combined Validation Test 🎯

**Purpose**: Verify that the tuned lateral and angular PID values work **together** in complex movement patterns.

### What the test does:
- **7 combination tests** that mix movements (forward/backward) with turns
  1. 24" forward + right 90° + 24" forward (L-shape right)
  2. 24" forward + left 90° + 24" forward (L-shape left)
  3. 24" square clockwise (4 sides, returns to origin)
  4. 24" square counter-clockwise (4 sides, returns to origin)
  5. 48" forward + right 90° + 48" forward (L-shape right, longer)
  6. 48" forward + left 90° + 48" forward (L-shape left, longer)
  7. 120" × 48" rectangle clockwise (long distance test)

- Measures both position accuracy and angle accuracy
- Logs detailed results including drift, timeouts, and performance insights

### How to run:

#### ✅ Before starting:
1. Have your **Lateral PID values** from Step 2
2. Have your **Angular PID values** from Step 3

#### 🚀 Starting the test:
1. From the **Tuning Menu**, tap **"PATH"**
2. A screen shows the PID values in use now. If you tuned since the program started, these are already your tuned values:
   ```
   PATH VALUES              tap to edit
   [ Drive kP / kD ]  [ Turn kP / kD ]
   [   3.5 / 10.2  ]  [  3.8 / 14.5  ]
   [     RESET     ]  [    START     ]
   ```

#### 📝 Checking your PID values:

- **The values are right:** tap **START**.
- **You need to change them**, for example because the program was restarted: tap the **Drive** or **Turn** box, set kP and then kD, then tap **START**.
  - The buttons change the value by 0.5 or 0.1. **SAVE** keeps it and **CANCEL** keeps the old one.
- **You want to drop your edits:** tap **RESET** (X). It brings back the values from before you opened this screen. Then tap **START**.
- **You want to leave:** press B. No test runs and nothing changes.

#### 🤖 During the test:
1. The robot runs tests 1-7, and tries a turn up to 3 more times if it ends more than 1.5° off
2. Between tests, you'll see:
   - The position error of the last test (in inches)
   - A picture of the next path from above. The blue dot is where the robot starts, facing up
   - The clear floor it needs, and on which side
3. Pick up the robot, place it at the NEW starting position, tap **READY**
4. While the robot drives, each finished side of the path turns green (within 1 inch) or red
5. **⚠️ The next test starts by itself after 30 seconds**, so be clear of the robot by then

#### ✅ What to look for:

**Position Error (Lateral)**:
- ✅ **GOOD**: < 2 inches average
- ⚠️ **OK**: 2-4 inches
- ❌ **POOR**: > 4 inches → Lateral PID needs re-tuning

**Angle Error (Angular)**:
- ✅ **GOOD**: < 3 degrees average
- ⚠️ **OK**: 3-6 degrees
- ❌ **POOR**: > 6 degrees → Angular PID needs re-tuning

#### 📊 Final results:
The test displays:
```
PATH  7 OF 7 RUN
Average position error 1.2"    Average turn error 2.1°
0.8  0.9  1.1  1.0  2.5  1.2  0.9    (one box per test)
```

The details go to `/usd/combined_pid_val.csv`:
- Turn bias (left vs right turns)
- Distance dependency (24" vs 48" tests)
- Closed-loop accuracy (squares returning to origin)
- Timeout issues
- Battery health status

### When tests are GOOD ✅:
- Average position error < 2 inches
- Average angle error < 3 degrees
- No timeouts on any tests
- All 7 tests complete successfully

**→ Your PID values are tuned correctly!**

### When tests are POOR ❌:
- Position errors too high → Increase **Lateral kP**
- Angle errors too high → Increase **Angular kP**
- Test overshoots/oscillates → Increase **kD**, or lower **kP**
- Test undershoots/too slow → Increase **kP**

**→ Go back to Step 2 or 3 and re-tune the problematic axis**

---

## Complete Workflow Summary

```
┌─────────────────────────────┐
│  STEP 1: IMU Validation     │ ← Verify IMU works
└──────────────┬──────────────┘
               ↓
┌─────────────────────────────┐
│ STEP 2: Lateral Tuning      │ ← Tune kP/kD for straight movement
│ Write down: kP = __, kD = __│     (10 rounds max, observe movement)
└──────────────┬──────────────┘
               ↓
┌─────────────────────────────┐
│ STEP 3: Angular Tuning      │ ← Tune kP/kD for rotation
│ Write down: kP = __, kD = __│     (10 rounds max, observe rotation)
└──────────────┬──────────────┘
               ↓
┌─────────────────────────────┐
│ STEP 4: Combined Validation │ ← Check your tuned values
│ Input Lat/Ang kP & kD       │ ← Run 7 tests combining moves+turns
│ Check results               │ ← Verify combined accuracy
└─────────────────────────────┘
       ↓ Good?    ↓ Bad?
      YES        NO
       ↓         ↓
    DONE!   → Re-tune Step 2 or 3
```

---

## Tips for Success

### IMU Validation:
- Place robot on **flat, even surface** (not carpet with bumps)
- **Calibrate IMU** first if you haven't done so recently
- Watch for consistent heading measurements

### Lateral Tuning:
- Use a **straight, clear path** (80 inches minimum)
- **Mark the target** line on the floor with tape
- Observe: Does it overshoot? Oscillate? Stop short?
- On the input screen, the ±0.5 buttons make big changes and the ±0.1 buttons fine-tune

### Angular Tuning:
- Use a **clear, open area** (robot spins in place)
- **Watch the rotation closely** - does it wobble? Overshoot?
- Each round is only 7 turns, takes 1-2 minutes

### Combined Validation:
- **Triple-check your kP/kD values** before entering them
- Use the input screen buttons: ±0.5 for big changes, ±0.1 for fine tuning
- If position error is high, increase Lateral **kP**
- If angle error is high, increase Angular **kP**
- If tests oscillate, **increase kD** or lower kP
- If results are consistent across all 7 tests, your PID is stable!

### General:
- Keep the **battery charged**. Combined validation warns you below 12.5 V
- **Write down final values** after tuning - don't rely on memory
- Save logs to SD card (they go to `/usd/` folder automatically)
- Update `drive.cpp` with final PID values for autonomous code

---

## Output Files

All results are logged to the SD card in `/usd/` folder:

| Filename | Contents |
|----------|----------|
| `imu_validation.csv` | IMU heading measurements |
| `lateral_pid_tune_kp<kP>_kd<kD>.csv` | Lateral tuning rounds & adjustments. The name holds the kP and kD you started with, for example `lateral_pid_tune_kp5.5_kd22.0.csv` |
| `angular_pid_tune_kp<kP>_kd<kD>.csv` | Angular tuning rounds & adjustments, named the same way |
| `lateral_round<N>_test<N>_kp<kP>_kd<kD>.txt` | Path of each lateral drive, as x,y points |
| `angular_round<N>_test<N>_kp<kP>_kd<kD>.txt` | Trace of each angular turn |
| `combined_pid_val.csv` | Combined validation details (moves/turns/errors) |
| `combined_test<N>.txt` | Path of each combined test, as x,y points |
| `push_check.csv` | Push check results |

A new run replaces an older file with the same name, except `push_check.csv`, which is added to. Copy the logs you want to keep.

Use these CSV files to analyze performance trends and make informed adjustments.

---

## Common Issues & Solutions

### "IMU Validation fails - heading errors too high"
- **Cause**: IMU not calibrated or tilted on surface
- **Fix**: Restart the program with the robot level and still so the IMU calibrates, then check the IMU mount. If only test 4 fails, tune the angular PID

### "Lateral tuning won't converge - still overshooting after 10 rounds"
- **Cause**: Starting kP too high, or wheel slippage
- **Fix**: Check wheel friction; reset to lower starting kP (2.0); check for wheel slippage or traction issues

### "Angular tuning oscillates badly"
- **Cause**: kD too low for motor response
- **Fix**: Increase kD value; check if motor gearboxes are worn

### "Combined test shows high position error in Test 7 (120x48 rect)"
- **Cause**: Distance-dependent drift; error accumulates over long movement
- **Fix**: Slight increase in Lateral kP; check wheel slip over distance

### "Combined test works but right turns have more error than left"
- **Cause**: Mechanical asymmetry (uneven wheel wear, misaligned drivetrain)
- **Fix**: Check wheel condition; verify robot drives straight without movement commands

---

## Next Steps After Tuning

Once combined validation passes:

1. **Update your code** with the final PID values. Change the numbers where the controllers are created, which is `src/drive.cpp` in this project:
   ```cpp
   lemlib::ControllerSettings lateral_controller(
       5.5, // kP: put your lateral kP here
       0,   // kI
       22,  // kD: put your lateral kD here
       // leave the rest as it is
   ```
   Do the same for `angular_controller`, then build and upload. Setting `lateral_controller.kP = ...` somewhere else in your code does not work, because LemLib copies the values when the chassis is created.

2. **Test autonomous routines** that use movement (moveToPoint, turnToHeading)

3. **Monitor during competitions** - battery voltage affects performance

4. **Keep an offline record** of your final PID values for future reference

---

## Questions?

Refer to the CSV log files for detailed per-test data, or re-run a specific test to gather more information about problematic movements.

Good luck with your PID tuning! 🚀
