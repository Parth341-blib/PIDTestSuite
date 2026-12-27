# Quick Reference Card - PID Value Input

## PID VALUES INPUT Screen (Step 4 - Combined Validation)

```
╔═════════════════════════════════════════╗
║        === PID VALUES INPUT ===         ║
║                                         ║
║  Enter PID values from your             ║
║  tuning sessions                        ║
║                                         ║
║  Use LATERAL tuning results:            ║
║  ╔─────────────────────────────╗        ║
║  ║  Lateral: kP=4.50 kD=12.00  ║        ║
║  ╚─────────────────────────────╝        ║
║                                         ║
║  Use ANGULAR tuning results:            ║
║  ╔─────────────────────────────╗        ║
║  ║  Angular: kP=4.50 kD=16.00  ║        ║
║  ╚─────────────────────────────╝        ║
║                                         ║
║  Tap to edit Lateral kP/kD              ║
║  then Angular kP/kD                     ║
║  Confirm all 4 values below             ║
║                                         ║
║  ┌──────────────────┐ ┌──────────────┐  ║
║  │  EDIT LATERAL    │ │ EDIT ANGULAR │  ║
║  └──────────────────┘ └──────────────┘  ║
║                                         ║
║  ┌──────────────────┐ ┌──────────────┐  ║
║  │CONFIRM VALUES    │ │SKIP/USE      │  ║
║  │                  │ │DEFAULTS      │  ║
║  └──────────────────┘ └──────────────┘  ║
║                                         ║
╚═════════════════════════════════════════╝
```

---

## Numeric Input Screen (When you tap EDIT)

```
╔═════════════════════════════════════════╗
║         Enter Lateral kP                ║
║                                         ║
║                                         ║
║              4.50                       ║
║              (Large Yellow Text)        ║
║                                         ║
║  Range: 0.50 to 10.00 | Step: 0.5      ║
║                                         ║
║  ┌─────────┬──────────┬────────┬───────┐║
║  │   INC   │   DEC    │  +0.1  │ -0.1  ││
║  │  (±0.5) │  (±0.5)  │        │       ││
║  └─────────┴──────────┴────────┴───────┘║
║                                         ║
║                                         ║
║                                         ║
║  ┌───────────────┬───────────────────┐  ║
║  │   CONFIRM     │      CANCEL       │  ║
║  └───────────────┴───────────────────┘  ║
║                                         ║
╚═════════════════════════════════════════╝
```

---

## Entering Lateral PID Values

### Step 1: Edit Lateral Values
**On the PID VALUES INPUT screen:**
- Tap [EDIT LATERAL] button

### Step 2: Set Lateral kP
**You'll see:**
```
Enter Lateral kP
        4.50
Range: 0.50 to 10.00 | Step: 0.5
```

**To adjust:**
- Tap [INC] to increase by 0.5 (e.g., 4.50 → 5.00)
- Tap [DEC] to decrease by 0.5 (e.g., 4.50 → 4.00)
- Tap [+0.1] to increase by 0.1 (e.g., 4.50 → 4.60)
- Tap [-0.1] to decrease by 0.1 (e.g., 4.50 → 4.40)

**Example:** You want to set kP to 3.45
```
Starting value: 4.50
Tap [DEC] once → 4.00
Tap [+0.1] five times → 4.50 → 4.60 → 4.70 → 4.80 → 4.90 → 5.00
Oops too high!
Tap [-0.1] many times → 3.45 ✓
Tap [CONFIRM]
```

### Step 3: Set Lateral kD
**You'll see:**
```
Enter Lateral kD
       12.00
Range: 2.00 to 25.00 | Step: 0.5
```

**Adjust similar to kP above**

**Example:** You want to set kD to 10.20
```
Starting value: 12.00
Tap [DEC] three times → 12.00 → 11.50 → 11.00 → 10.50
Tap [-0.1] three times → 10.50 → 10.40 → 10.30 → 10.20 ✓
Tap [CONFIRM]
```

---

## Entering Angular PID Values

### Step 4: Edit Angular Values
**Back on the PID VALUES INPUT screen:**
- Tap [EDIT ANGULAR] button

### Step 5: Set Angular kP
**You'll see:**
```
Enter Angular kP
        4.50
Range: 0.50 to 10.00 | Step: 0.5
```

**Adjust using [INC], [DEC], [+0.1], [-0.1]** (same as lateral kP)

### Step 6: Set Angular kD
**You'll see:**
```
Enter Angular kD
       16.00
Range: 2.00 to 30.00 | Step: 0.5
```

**Adjust using the four buttons above** (same method)

---

## Confirming Your Values

**After entering all 4 PID values:**

1. Tap [CONFIRM VALUES] button

2. You'll see the initial instructions screen showing:
   ```
   Using YOUR PID values from tuning:
       Lat: kP=3.45 kD=10.20
       Ang: kP=3.80 kD=14.50
   ```

3. Tap [READY] to start the 7 tests

---

## What the Buttons Do

| Button | Effect | Example |
|--------|--------|---------|
| **[INC]** | +0.5 steps | 4.50 → 5.00 → 5.50 |
| **[DEC]** | -0.5 steps | 4.50 → 4.00 → 3.50 |
| **[+0.1]** | +0.1 fine-tuning | 4.50 → 4.60 → 4.70 |
| **[-0.1]** | -0.1 fine-tuning | 4.50 → 4.40 → 4.30 |
| **[CONFIRM]** | Save value & next | Goes to next input screen |
| **[CANCEL]** | Skip this value | Keep the default |

---

## Expected Value Ranges (From Your Tuning)

### Lateral PID
- **kP Range:** 0.5 to 10.0 (typical: 2.5-4.5)
- **kD Range:** 2.0 to 25.0 (typical: 8.0-12.0)

### Angular PID
- **kP Range:** 0.5 to 10.0 (typical: 3.0-5.0)
- **kD Range:** 2.0 to 30.0 (typical: 12.0-18.0)

---

## Example: Complete Input Sequence

### You wrote down from Step 2 & 3:
```
Lateral:  kP = 3.45, kD = 10.20
Angular:  kP = 3.80, kD = 14.50
```

### Complete input process:
```
1. Tap [EDIT LATERAL]
   ├─ Screen: "Enter Lateral kP"
   ├─ Current: 4.50 (default)
   ├─ Adjust to: 3.45
   └─ Tap [CONFIRM]

2. Screen: "Enter Lateral kD"
   ├─ Current: 12.00 (default)
   ├─ Adjust to: 10.20
   └─ Tap [CONFIRM]

3. You're back at main PID INPUT screen
   └─ Shows: Lat: kP=3.45 kD=10.20 ✓

4. Tap [EDIT ANGULAR]
   ├─ Screen: "Enter Angular kP"
   ├─ Current: 4.50 (default)
   ├─ Adjust to: 3.80
   └─ Tap [CONFIRM]

5. Screen: "Enter Angular kD"
   ├─ Current: 16.00 (default)
   ├─ Adjust to: 14.50
   └─ Tap [CONFIRM]

6. You're back at main PID INPUT screen
   └─ Shows: Ang: kP=3.80 kD=14.50 ✓

7. All 4 values entered! Tap [CONFIRM VALUES]

8. Tests begin with YOUR tuned values!
```

---

## Tips for Entering Values

### ✅ Do This:
- Write down your tuning values CLEARLY from Steps 2-3
- Double-check values before tapping [CONFIRM]
- Use [INC]/[DEC] for big changes, [±0.1] for fine-tuning
- Take your time - hitting wrong buttons resets value

### ❌ Don't Do This:
- Don't rely on memory - WRITE DOWN tuning results
- Don't hit multiple buttons rapidly - they queue
- Don't try to enter values outside the allowed range (buttons prevent this)
- Don't worry about decimal precision - system allows ±0.1 steps

---

## If You Make a Mistake

### Wrong Value Entered?
1. Notice it on the confirmation screen (shows your entered values)
2. Re-run Combined Validation
3. When PID INPUT screen appears, tap [EDIT LATERAL] or [EDIT ANGULAR] again
4. Adjust to correct value
5. Tap [CONFIRM VALUES]

### Can't Get Exact Value?
- The input interface only goes in 0.1 increments
- Good enough! (0.05 difference is negligible)
- Example: Want 10.15? Can use 10.10 or 10.20
- System will work with either

### Accidentally Hit [CANCEL]?
- It skips that value and keeps the previous default
- You can re-run and adjust if needed
- Or use [SKIP/USE DEFAULTS] if you want to compare

---

## Controller Display During Input

While you're entering values, the controller (hand-held unit) shows:

```
Line 0: "Input Lateral kP    "
Line 1: "Val=4.50 Step=0.5   "
```

This helps confirm you're on the right input screen!

---

## Post-Input Confirmation

After you tap [CONFIRM VALUES], you'll see:

```
=== COMBINED PID VALIDATION ===
Validates angular + lateral PID working together.
...
Using YOUR PID values from tuning:
    Lat: kP=3.45 kD=10.20  ← YOUR VALUES HERE
    Ang: kP=3.80 kD=14.50  ← YOUR VALUES HERE
FIRST: 24" ahead + 24" to the RIGHT
  Face STRAIGHT, clear 24" ahead & 24" right

               → Start in 60s or tap READY
```

✅ Verify your values are shown correctly!
✅ If correct, tap [READY] or wait for auto-start
✅ Tests begin with your exact PID values!

---

**Good luck tuning! 🎯**
