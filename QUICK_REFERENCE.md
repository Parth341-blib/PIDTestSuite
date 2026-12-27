# Quick Reference: Checking PID Values

This covers the **PID VALUES INPUT** screen in Step 4, Combined Validation. The other steps are in [PID_TUNING_WORKFLOW.md](PID_TUNING_WORKFLOW.md).

## Do you need to enter anything?

Usually not. The screen opens with the values in use now, and the tuners put their results there. If you tuned since the program started, check the numbers and tap **CONFIRM VALUES**.

Enter values by hand only if the program was restarted after tuning, because the brain forgets tuned values when the program stops, or if you want to try other numbers.

## The screen

```
=== PID VALUES INPUT ===
Lateral: kP=3.45  kD=10.20
Angular: kP=3.80  kD=14.50

[EDIT LATERAL]    [EDIT ANGULAR]
[CONFIRM VALUES]  [SKIP/USE CURRENT GAINS]
```

| Button | Controller | What it does |
|--------|-----------|--------------|
| **EDIT LATERAL** | Select it, press A | Sets lateral kP, then lateral kD |
| **EDIT ANGULAR** | Select it, press A | Sets angular kP, then angular kD |
| **CONFIRM VALUES** | Select it, press A | Uses the values on the screen and goes to the tests |
| **SKIP/USE CURRENT GAINS** | X | Drops your edits and goes to the tests with the values that were in use before |
| (none) | B | Goes back without running a test or changing anything |

## Changing a value

```
Enter Lateral kP
      3.45
Range: 0.30 to 15.00

[INC]  [DEC]  [+0.1]  [-0.1]
[CONFIRM]     [CANCEL]
```

| Button | What it does | Example |
|--------|--------------|---------|
| **INC** | Adds 0.5 | 4.50 → 5.00 |
| **DEC** | Subtracts 0.5 | 4.50 → 4.00 |
| **+0.1** | Adds 0.1 | 4.50 → 4.60 |
| **-0.1** | Subtracts 0.1 | 4.50 → 4.40 |
| **CONFIRM** | Keeps the value and goes on | |
| **CANCEL** | Keeps the old value. On a kP screen it also skips the kD screen | |

**Example:** to go from 4.50 to 3.80, tap DEC once (4.00), then -0.1 twice (3.80), then CONFIRM.

The buttons move in steps of 0.1, so you may not hit a value like 3.45 exactly. The nearest 0.1 is close enough for a test.

## Allowed ranges on this screen

| Value | Min | Max |
|-------|-----|-----|
| Lateral kP | 0.3 | 15 |
| Lateral kD | 0 | 60 |
| Angular kP | 0.5 | 20 |
| Angular kD | 2 | 80 |

## Before the robot moves

The next screen shows the values that will be used and the space the first test needs. **The robot starts by itself after 30 seconds**, or as soon as you tap READY. The same goes for the gap between tests.

If a value is wrong, fix it before then, or tap **SKIP** to stop. SKIP is described in [PUSH_CHECK.md](PUSH_CHECK.md). To enter the values again, run Combined Validation again.
