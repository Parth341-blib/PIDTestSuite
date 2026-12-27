# Complete PID Tuning & Validation Workflow

## Overview
This document describes the comprehensive 4-step workflow for tuning and validating PID values on your VEX robot using the PID Test Suite.

---

## Step 1: IMU Validation ✓

**Purpose**: Verify that the IMU (Inertial Measurement Unit) is correctly placed and functioning properly.

### What the test does:
- Measures heading/rotation accuracy
- Checks IMU sensor calibration
- Validates that the robot knows its orientation

### How to run:
1. From the **Tuning Menu**, tap **"1. IMU VALIDATION"**
2. Place the robot on a flat space, pointing in a known direction
3. The robot will turn through various angles (45°, 90°, 180°, 270°, etc.)
4. Observe the brain screen to see if heading measurements are accurate
5. The test will log results to `/usd/imu_validation.csv`

### What to look for:
- ✅ **PASS**: All turns settle quickly, heading errors < 2°
- ❌ **FAIL**: Large heading errors, oscillation, or timeout errors
  - If failed, recalibrate IMU (calibrate on flat surface with no tilt)

### When to continue:
- **Proceed to Step 2** only if IMU validation passes
- If IMU is faulty, tuning will be unreliable

---

## Step 2: Lateral (Straight-Line) PID Tuning 📏

**Purpose**: Tune the kP and kD values for **lateral / straight-line movement**.

### What the test does:
- Runs the robot forward and backward at various distances (12", 24", 48", 72")
- Measures position accuracy (how far off the target it ends up)
- Auto-classifies behavior based on trajectory:
  - **Overshoot**: Robot moves past the target
  - **Undershoot**: Robot stops short of the target
  - **Oscillates**: Robot wobbles around the target
  - **Too Slow**: Robot moves slowly, reaches target late
  - **Too Aggressive**: Robot jerks abruptly
  - **Looks Good**: Movement is smooth and accurate

### How to run:
1. From the **Tuning Menu**, tap **"3. LATERAL PID TUNING"**
2. Clear a **6-foot straight path** in front of the robot
3. Place the robot at the starting line pointing straight
4. The robot will run up to **10 rounds** of tests
5. After each round, tap one of 7 buttons describing what you observed
6. The system will adjust kP and kD values based on your feedback
7. Repeat until you select **"6. LOOKS GOOD!"**

### How to respond to observations:

| Button | What to do |
|--------|-----------|
| **1. OVERSHOOT** | Robot moved too far past the target | → kP decreased |
| **2. UNDERSHOOT** | Robot didn't reach the target | → kP increased |
| **3. OSCILLATES** | Robot wobbled/oscillated | → kD decreased |
| **4. TOO SLOW** | Robot moved slowly or timed out | → kP/kD increased |
| **5. TOO AGGRESSIVE** | Robot jerked abruptly/fast snap | → kP/kD decreased |
| **6. LOOKS GOOD!** | Movement is smooth and accurate | → Test exits, values saved |

### Final values:
When the test completes, you'll see:
```
=== LATERAL PID TUNING COMPLETE ===
FINAL: kP = X.XX   kD = X.XX
Started: kP=X.XX kD=X.XX
```

**📝 IMPORTANT: Write down the FINAL kP and kD values!**

Example:
```
Lateral PID Final Values
kP = 3.45
kD = 10.20
```

### Expected ranges:
- **kP**: 1.0 to 8.0 (typical: 2.5 to 4.5)
- **kD**: 3.0 to 20.0 (typical: 8.0 to 12.0)

---

## Step 3: Angular (Rotation) PID Tuning 🔄

**Purpose**: Tune the kP and kD values for **angular / rotation movement**.

### What the test does:
- Turns the robot to various angles (45°, 90°, 135°, 180°, 270°, 330°)
- Measures heading accuracy (how far off the target angle it ends up)
- Auto-classifies rotation behavior:
  - **Overshoot**: Robot rotates past the target angle
  - **Undershoot**: Robot doesn't rotate far enough
  - **Oscillates**: Robot wobbles back-and-forth during rotation
  - **Too Slow**: Rotation completes slowly
  - **Too Aggressive**: Rotation is jerky/snappy
  - **Looks Good**: Rotation is smooth and accurate

### How to run:
1. From the **Tuning Menu**, tap **"2. ANGULAR PID TUNING"**
2. Clear a **4-foot square area** around the robot (it will rotate in place)
3. The robot will run up to **10 rounds** of turn tests
4. After each round, tap what you observed (same 7 buttons as lateral tuning)
5. The system adjusts kP and kD based on your feedback
6. Repeat until you select **"6. LOOKS GOOD!"**

### How to respond to observations:

| Button | What to do |
|--------|-----------|
| **1. OVERSHOOT** | Rotated too far past the target angle | → kP decreased |
| **2. UNDERSHOOT** | Didn't rotate far enough | → kP increased |
| **3. OSCILLATES** | Wobbled side-to-side during rotation | → kD decreased |
| **4. TOO SLOW** | Rotation was slow/timed out | → kP/kD increased |
| **5. TOO AGGRESSIVE** | Very jerky/fast rotation | → kP/kD decreased |
| **6. LOOKS GOOD!** | Smooth and accurate rotation | → Test exits, values saved |

### Final values:
When the test completes, you'll see:
```
=== ANGULAR PID TUNING COMPLETE ===
FINAL: kP = X.XX   kD = X.XX
Started: kP=X.XX kD=X.XX
```

**📝 IMPORTANT: Write down the FINAL kP and kD values!**

Example:
```
Angular PID Final Values
kP = 3.80
kD = 14.50
```

### Expected ranges:
- **kP**: 1.0 to 8.0 (typical: 3.0 to 5.0)
- **kD**: 5.0 to 25.0 (typical: 12.0 to 18.0)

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
1. From the **Tuning Menu**, tap **"4. COMBINED VALIDATION"**
2. A screen appears asking for PID values:
   ```
   === PID VALUES INPUT ===
   Enter PID values from your tuning sessions
   
   Lateral: kP=4.50  kD=12.00  [EDIT]
   Angular: kP=4.50  kD=16.00  [EDIT]
   ```

#### 📝 Entering your PID values:

**Option A: Enter your tuned values**
1. Tap **[EDIT LATERAL]** button
2. Adjust **Lateral kP** using +/- buttons
   - Tap [INC] / [DEC] for ±0.5 steps
   - Tap [+0.1] / [-0.1] for fine adjustments
   - Tap [CONFIRM] when correct
3. Adjust **Lateral kD** similarly
4. Tap **[EDIT ANGULAR]** button
5. Adjust **Angular kP** and **Angular kD** the same way
6. Tap **[CONFIRM VALUES]** to start tests with your values

**Option B: Use default values**
- Tap **[SKIP/USE DEFAULTS]** to run with factory defaults
- (Good for comparing tuned vs default performance)

#### 🤖 During the test:
1. The robot will run tests 1-7
2. Between tests, you'll see:
   - Current position error (in inches)
   - Angular error (in degrees)
   - Instructions for **repositioning** the robot
3. Pick up the robot, place it at the NEW starting position, tap **[READY]**
4. The screen shows required space and placement alignment
5. Allow **1 minute** between tests for repositioning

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
=== COMBINED PID VALIDATION DONE ===
Lat: kP=3.45 kD=10.20
Ang: kP=3.80 kD=14.50
Tests: 7/7 completed

Avg pos err: 1.2"  Max: 2.5" (Test 5)
Avg ang err: 2.1 deg  Max: 4.2 deg (Test 3)
```

Plus detailed insights:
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
- Test overshoots/oscillates → Decrease **kD**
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
│ Write down: kP = __, kD = __│     (6 rounds max, observe movement)
└──────────────┬──────────────┘
               ↓
┌─────────────────────────────┐
│ STEP 3: Angular Tuning      │ ← Tune kP/kD for rotation
│ Write down: kP = __, kD = __│     (6 rounds max, observe rotation)
└──────────────┬──────────────┘
               ↓
┌─────────────────────────────┐
│ STEP 4: Combined Validation │ ← Enter your tuned values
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
- Use a **straight, clear path** (6 feet minimum)
- **Mark the target** line on the floor with tape
- Observe: Does it overshoot? Oscillate? Stop short?
- Each tap of +/- button adjusts by 0.5; fine-tune with ±0.1 buttons

### Angular Tuning:
- Use a **clear, open area** (robot spins in place)
- **Watch the rotation closely** - does it wobble? Overshoot?
- Each round is only 7 turns, takes 1-2 minutes

### Combined Validation:
- **Triple-check your kP/kD values** before entering them
- Use the input screen buttons: INC/DEC for big changes, +0.1/-0.1 for fine tuning
- If position error is high, increase Lateral **kP**
- If angle error is high, increase Angular **kP**
- If tests oscillate, **decrease kD**
- If results are consistent across all 7 tests, your PID is stable!

### General:
- Keep **battery charged** (> 13V) for consistent results
- **Write down final values** after tuning - don't rely on memory
- Save logs to SD card (they go to `/usd/` folder automatically)
- Update `drive.cpp` with final PID values for autonomous code

---

## Output Files

All results are logged to the SD card in `/usd/` folder:

| Filename | Contents |
|----------|----------|
| `imu_validation.csv` | IMU heading measurements |
| `lateral_pid_tune.csv` | Lateral tuning rounds & adjustments |
| `angular_pid_tune.csv` | Angular tuning rounds & adjustments |
| `combined_pid_val.csv` | Combined validation details (moves/turns/errors) |

Use these CSV files to analyze performance trends and make informed adjustments.

---

## Common Issues & Solutions

### "IMU Validation fails - heading errors too high"
- **Cause**: IMU not calibrated or tilted on surface
- **Fix**: Calibrate IMU on flat surface; place robot level; check for mechanical issues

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

1. **Update your code** with final PID values:
   ```cpp
   // In drive.cpp or initialization:
   lateral_controller.kP = X.XX;   // Your lateral kP
   lateral_controller.kD = X.XX;   // Your lateral kD
   angular_controller.kP = X.XX;   // Your angular kP
   angular_controller.kD = X.XX;   // Your angular kD
   ```

2. **Test autonomous routines** that use movement (moveToPoint, turnToHeading)

3. **Monitor during competitions** - battery voltage affects performance

4. **Keep an offline record** of your final PID values for future reference

---

## Questions?

Refer to the CSV log files for detailed per-test data, or re-run a specific test to gather more information about problematic movements.

Good luck with your PID tuning! 🚀
