# PID Test Suite - Workflow Implementation Summary

> **Note:** this describes how the workflow was first built. The brain screens have been redesigned since, so the pictures and button names here are the old ones. [PID_TUNING_WORKFLOW.md](PID_TUNING_WORKFLOW.md) and [QUICK_REFERENCE.md](QUICK_REFERENCE.md) match the screens now.

> These are notes on how the input screen was first added. For how the tuner works today, read [PID_TUNING_WORKFLOW.md](PID_TUNING_WORKFLOW.md).

## What Was Changed

### 1. New Input Function (brain_ui.h)

Added `inputDecimal()` function that provides an interactive touchscreen interface for users to enter numeric values:

```cpp
bool inputDecimal(const char* label, double minVal, double maxVal, double& outValue, int decimals = 2)
```

**Features:**
- Large on-screen display of current value
- 4 input buttons: [INC] (+0.5) [DEC] (-0.5) [+0.1] [-0.1]
- [CONFIRM] to save, [CANCEL] to keep the old value
- Shows the allowed range
- Updates controller display with current value

**Example usage:**
```
=========================================
Enter Lateral kP
     3.45
Range: 0.30 to 15.00
[INC]     [DEC]     [+0.1]   [-0.1]


[CONFIRM]            [CANCEL]
=========================================
```

---

### 2. Enhanced Combined Validation (combined_validation.h)

**Before:** Hardcoded PID values
```cpp
lateral_controller.kP = 4.5;
lateral_controller.kD = 12.0;
angular_controller.kP = 4.5;
angular_controller.kD = 16.0;
```

**After:** Interactive input screen that starts from the values in use, so tuned gains carry over

#### New PID Input Screen:
```
=========================================
=== PID VALUES INPUT ===

Lateral: kP=3.45  kD=10.20
Angular: kP=3.80  kD=14.50

[EDIT LATERAL]    [EDIT ANGULAR]
[CONFIRM VALUES]  [SKIP/USE CURRENT GAINS]
=========================================
```

#### Features:
1. **Display current values** clearly showing lateral and angular PID
2. **[EDIT LATERAL]** button → allows user to input:
   - Lateral kP (range 0.3 to 15)
   - Lateral kD (range 0 to 60)
3. **[EDIT ANGULAR]** button → allows user to input:
   - Angular kP (range 0.5 to 20)
   - Angular kD (range 2 to 80)
4. **[CONFIRM VALUES]** → starts test with entered values
5. **[SKIP/USE CURRENT GAINS]** → drops any edits and runs with the values that were in use before
6. **B** on the controller → goes back without running anything

#### Updated Test Display:
Throughout the test run, the brain shows the actual values being used:

**Initial Instructions Screen:**
```
=== COMBINED PID VALIDATION ===
...
Using YOUR PID values from tuning:
    Lat: kP=3.45 kD=10.20
    Ang: kP=3.80 kD=14.50
```

**Final Results Screen:**
```
=== COMBINED PID VALIDATION DONE ===
Lat: kP=3.45 kD=10.20
Ang: kP=3.80 kD=14.50
Tests: 7/7 completed

Avg pos err: 1.2"  Max: 2.5"
Avg ang err: 2.1 deg  Max: 4.2 deg
```

#### Logging:
PID values used are now logged to CSV with each run:
```
EVENT: SESSION_START
Detail: "Ang kP=3.80 kD=14.50 | Lat kP=3.45 kD=10.20 | Batt=13200mV 100%"
```

---

### 3. Comprehensive Workflow Guide (PID_TUNING_WORKFLOW.md)

A complete 12-section markdown document explaining:

#### Section 1: Step 1 - IMU Validation
- What it does
- How to run it
- What to look for (pass/fail criteria)

#### Section 2: Step 2 - Lateral PID Tuning
- Purpose: tune kP/kD for straight-line movement
- 7-button observation UI (Overshoot/Undershoot/Oscillate/etc.)
- How auto-adjustment works
- Expected value ranges
- **How to capture final values** with clear example

#### Section 3: Step 3 - Angular PID Tuning
- Purpose: tune kP/kD for rotation
- Same 7-button observation UI
- How rotation behavior maps to adjustments
- Expected value ranges
- **How to capture final values** with clear example

#### Section 4: Step 4 - Combined Validation
- What the 7 tests are (L-shapes, squares, rectangle)
- **How to check or change your tuned values**
- Input screen walkthrough with specific button locations
- How to use [INC]/[DEC]/[±0.1] buttons
- What to look for in final results
- When to proceed vs. re-tune

#### Additional Sections:
- Complete workflow diagram showing all 4 steps
- Tips for success (flat surfaces, clear paths, etc.)
- Common issues & solutions (IMU calibration, wheel slip, etc.)
- Output files reference (CSV locations)
- Next steps (updating drive.cpp)

---

## Complete User Workflow

### The 4-Step Process (Your Desired Workflow):

```
STEP 1: IMU Validation
├─ Run: Tuning Menu → "1. IMU VALIDATION"
├─ Verify: All 5 tests pass (test 4 needs a tuned angular PID)
└─ Proceed: If pass, continue to Step 2

STEP 2: Lateral PID Tuning
├─ Run: Tuning Menu → "3. LATERAL PID TUNING"
├─ Action: Tap feedback buttons after each round
│         (Overshoot/Undershoot/Oscillate/etc.)
├─ System: Auto-adjusts kP/kD based on observations
├─ Stop: When you tap "6. LOOKS GOOD!"
├─ Result: Screen shows final values
└─ WRITE DOWN: Lateral kP = ____ , Lateral kD = ____

STEP 3: Angular PID Tuning
├─ Run: Tuning Menu → "2. ANGULAR PID TUNING"
├─ Action: Tap feedback buttons after each round
├─ System: Auto-adjusts kP/kD based on observations
├─ Stop: When you tap "6. LOOKS GOOD!"
├─ Result: Screen shows final values
└─ WRITE DOWN: Angular kP = ____ , Angular kD = ____

STEP 4: Combined Validation (YOUR NEW WORKFLOW!)
├─ Run: Tuning Menu → "4. COMBINED VALIDATION"
├─ NEW SCREEN: "PID VALUES INPUT"
│  ├─ Shows the lateral and angular values in use (your tuned ones)
│  ├─ [EDIT LATERAL] - change them if they are wrong
│  └─ [EDIT ANGULAR] - change them if they are wrong
├─ To change a value: Use the numeric input buttons:
│  ├─ [INC] for +0.5 steps
│  ├─ [DEC] for -0.5 steps
│  ├─ [+0.1] for fine-tuning
│  └─ [-0.1] for fine-tuning down
├─ Confirm: [CONFIRM VALUES] to start tests
├─ Run: 7 combined movement tests
│  ├─ Test 1: 24" L-shape right
│  ├─ Test 2: 24" L-shape left
│  ├─ Test 3: 24" square CW
│  ├─ Test 4: 24" square CCW
│  ├─ Test 5: 48" L-shape right
│  ├─ Test 6: 48" L-shape left
│  └─ Test 7: 120x48 rectangle CW
├─ Result: Shows position/angle errors for each test
└─ Decision:
   ├─ IF good (pos err < 2", angle err < 3°)
   │  └─ SUCCESS! Use these values in your code
   └─ IF poor
      └─ Re-run Step 2 or 3 to improve tuning
```

---

## Key Features of the Implementation

### ✅ User-Centric Design
- Clear visual feedback at every step
- Combined test starts from the tuned values instead of hardcoded ones
- Per-value editing (change only what you want to adjust)
- B leaves without changing anything

### ✅ Input Flexibility
- Large ±0.5 steps for quick adjustments
- Fine ±0.1 steps for precision tuning
- Value ranges enforced (can't go outside reasonable bounds)
- Easy CONFIRM/CANCEL interface

### ✅ Complete Traceability
- Logged which actual PID values were used in each test
- Session start detail includes user-input values
- Final summary shows exact values that ran
- CSV logs reference the values for later analysis

### ✅ Comprehensive Documentation
- 12-section workflow guide with examples
- Expected value ranges for each parameter
- Troubleshooting common issues
- Tips for success at each step
- Next steps after tuning completes

---

## Files Modified/Created

### Modified Files:
1. **include/pidtestsuite/brain_ui.h**
   - Added `inputDecimal()` function for numeric input
   - ~70 lines of new code

2. **include/pidtestsuite/combined_validation.h**
   - Replaced hardcoded PID values with interactive input screen
   - Updated initial instructions to show user values
   - Updated final summary to show user values
   - Updated session logging to log actual values used
   - ~50 lines changed, ~100 lines added

### Created Files:
1. **PID_TUNING_WORKFLOW.md** (in project root)
   - Comprehensive user guide
   - ~500 lines of documentation
   - Can be printed or referenced offline

---

## How to Use the New System

### During Lateral Tuning:
1. After selecting "LOOKS GOOD!" observe the final values screen
2. Write down: **Lateral kP = X.XX** and **Lateral kD = X.XX**
   (Example: Lat kP = 3.45, Lat kD = 10.20)

### During Angular Tuning:
1. After selecting "LOOKS GOOD!" observe the final values screen
2. Write down: **Angular kP = X.XX** and **Angular kD = X.XX**
   (Example: Ang kP = 3.80, Ang kD = 14.50)

### Running Combined Validation:
1. Select "4. COMBINED VALIDATION" from menu
2. Wait for "PID VALUES INPUT" screen
3. If the values shown are already your tuned ones, tap [CONFIRM VALUES]. If not, tap [EDIT LATERAL]
   - Screen shows "Enter Lateral kP"
   - Use [INC]/[DEC] or [±0.1] to set your value
   - Tap [CONFIRM]
   - Screen shows "Enter Lateral kD"
   - Use buttons to set your value
   - Tap [CONFIRM]
4. Tap [EDIT ANGULAR]
   - Repeat the same process for Angular kP and kD
5. Tap [CONFIRM VALUES]
6. Tests run with YOUR tuned values!

---

## Expected Outcome

Users can now perform the exact workflow they requested:

✅ **Step 1:** IMU Validation (confirms IMU works)  
✅ **Step 2:** Lateral Tuning (auto-tune, capture values)  
✅ **Step 3:** Angular Tuning (auto-tune, capture values)  
✅ **Step 4:** Combined Test starts from the tuned values and lets you change them  

**Result:** Combined test validates that the tuned values work together in complex movement patterns, not hardcoded defaults.

---

## Testing Recommendations

### To test the new input screen:
1. Build and deploy the project
2. Run Combined Validation from the menu
3. Verify the "PID VALUES INPUT" screen appears
4. Test each input button:
   - [INC] should increase by 0.5
   - [DEC] should decrease by 0.5
   - [+0.1] should increase by 0.1
   - [-0.1] should decrease by 0.1
5. Try entering various values (within the range)
6. Verify values appear in initial instructions and final summary

### To test the complete workflow:
1. Run IMU validation → verify it passes
2. Run Lateral tuning → write down final values
3. Run Angular tuning → write down final values
4. Run Combined validation with entered values
5. Verify CSV files log the correct values used

---

## Summary

The PID Test Suite now supports your desired 4-step workflow:
1. **Validate** IMU is working
2. **Tune** Lateral PID (kP, kD) automatically
3. **Tune** Angular PID (kP, kD) automatically  
4. **Test** Combined validation with YOUR tuned values (not hardcoded!)

The implementation ensures users can:
- ✅ Enter PID values with an intuitive touchscreen interface
- ✅ See which values are actually being used in tests
- ✅ Verify tuned values work together
- ✅ Easily re-test if needed with different values
- ✅ Follow a comprehensive step-by-step guide

No more hardcoded values. Every Combined test runs with the values in use, or the ones you enter. 🚀
