# Quick Reference: Checking PID Values

This covers the values screen that opens when you tap **PATH** (Step 4). TURN and DRIVE open the same kind of screen, with one box for kP and one for kD. The other steps are in [PID_TUNING_WORKFLOW.md](PID_TUNING_WORKFLOW.md).

## Do you need to enter anything?

Usually not. The screen opens with the values in use now, and the tuners put their results there. If you tuned since the program started, check the numbers and tap **START**.

Enter values by hand only if the program was restarted after tuning, because the brain forgets tuned values when the program stops, or if you want to try other numbers.

## The screen

```
PATH VALUES              tap to edit
[ Drive kP / kD ]  [ Turn kP / kD ]
[   3.5 / 10.2  ]  [  3.8 / 14.5  ]
[     RESET     ]  [    START     ]
```

| Button | Controller | What it does |
|--------|-----------|--------------|
| **Drive box** | Select it, press A | Sets the drive (lateral) kP, then kD |
| **Turn box** | Select it, press A | Sets the turn (angular) kP, then kD |
| **START** | Select it, press A | Uses the values on the screen and goes on |
| **RESET** | X | Brings back the values from before your edits, and stays on this screen |
| (none) | B | Goes back to the menu without running or changing anything |

## Changing a value

```
Drive kP                 0.3 to 15
             3.45
[-0.5]  [-0.1]  [+0.1]  [+0.5]
[   CANCEL   ]  [    SAVE    ]
```

**SAVE** keeps the value. **CANCEL** (B) keeps the old one, and on a kP screen of PATH it also skips the kD screen.

**Example:** to go from 4.50 to 3.80, tap -0.5 once (4.00), then -0.1 twice (3.80), then SAVE.

The buttons move in steps of 0.1, so you may not hit a value like 3.45 exactly. The nearest 0.1 is close enough for a test.

## Allowed ranges in PATH

| Value | Min | Max |
|-------|-----|-----|
| Drive kP | 0.3 | 15 |
| Drive kD | 0 | 60 |
| Turn kP | 0.5 | 20 |
| Turn kD | 2 | 80 |

## Before the robot moves

The next screen shows the first path and the floor it needs. **The robot starts by itself after 30 seconds**, or as soon as you tap READY. The same goes for the gap between tests.

If a value is wrong, tap **SKIP** before then. SKIP is described in [PUSH_CHECK.md](PUSH_CHECK.md). To enter the values again, open PATH again.
