#pragma once

#include "pidtestsuite/common.h"

// Shared UI Button structure for V5 Brain touchscreen
struct UIButton {
    int16_t x0, y0, x1, y1;
    uint32_t color;
    const char* label1;
    const char* label2;
};

// Draw a single button on the brain screen
inline void drawButton(const UIButton& b) {
    pros::screen::set_pen(b.color);
    pros::screen::fill_rect(b.x0, b.y0, b.x1, b.y1);
    pros::screen::set_pen(0xFFFFFF);
    int tx = b.x0 + 4;
    int ty = b.y0 + 4;
    pros::screen::print(TEXT_SMALL, tx, ty, "%s", b.label1);
    if (b.label2 && b.label2[0])
        pros::screen::print(TEXT_SMALL, tx, ty + 17, "%s", b.label2);
}

// Check if a button was tapped; returns true if hit
inline bool buttonHit(const UIButton& b) {
    pros::screen_touch_status_s_t t = pros::screen::touch_status();
    if (t.touch_status == pros::E_TOUCH_PRESSED) {
        return (t.x >= b.x0 && t.x <= b.x1 && t.y >= b.y0 && t.y <= b.y1);
    }
    return false;
}

// Draw an array of buttons
inline void drawButtonArray(const UIButton* buttons, int count) {
    for (int i = 0; i < count; i++) {
        drawButton(buttons[i]);
    }
}

// Detect which button in an array was pressed; returns index or -1
inline int detectButtonPress(const UIButton* buttons, int count) {
    pros::screen_touch_status_s_t touch = pros::screen::touch_status();
    if (touch.touch_status == pros::E_TOUCH_PRESSED) {
        for (int i = 0; i < count; i++) {
            if (touch.x >= buttons[i].x0 && touch.x <= buttons[i].x1 &&
                touch.y >= buttons[i].y0 && touch.y <= buttons[i].y1) {
                return i;
            }
        }
    }
    return -1;
}

// Draw a horizontal progress bar
inline void drawProgressBar(int x, int y, int w, int h, int pct, uint32_t fg, uint32_t bg) {
    pros::screen::set_pen(bg);
    pros::screen::fill_rect(x, y, x + w, y + h);
    int filled = (w * pct) / 100;
    pros::screen::set_pen(fg);
    pros::screen::fill_rect(x, y, x + filled, y + h);
}

// Wait until the finger is off the screen (2 s at most), so one tap is not read twice.
// E_TOUCH_RELEASED is the normal idle state. A finger that stays down reads as
// E_TOUCH_PRESSED first and E_TOUCH_HELD after that.
inline void drainTouch() {
    for (int i = 0; i < 100; i++) {
        pros::last_touch_e_t status = pros::screen::touch_status().touch_status;
        if (status != pros::E_TOUCH_PRESSED && status != pros::E_TOUCH_HELD) break;
        pros::delay(20);
    }
    pros::delay(50);
}

// Drain stale controller button events (wait until all buttons released)
inline void drainController() {
    for (int i = 0; i < 50; i++) {
        // Check if any button is still pressed
        bool anyPressed = controller.get_digital(DIGITAL_UP) ||
                          controller.get_digital(DIGITAL_DOWN) ||
                          controller.get_digital(DIGITAL_LEFT) ||
                          controller.get_digital(DIGITAL_RIGHT) ||
                          controller.get_digital(DIGITAL_A) ||
                          controller.get_digital(DIGITAL_B);
        if (!anyPressed) break;
        pros::delay(20);
    }
    pros::delay(150);  // Extra buffer to clear internal input queue
}

// Wait for a READY button tap with countdown timer
// Returns true if operator tapped READY before countdown expired
// Supports: Touchscreen tap OR A button press
inline bool waitReadyOrCountdown(int seconds, const char* ctrlMsg) {
    UIButton btnReady = {340, 200, 475, 235, 0x44CC44, "READY", ""};
    drainTouch();

    for (int sec = seconds; sec > 0; sec--) {
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_SMALL, 5, 175,
            "  Auto-start in %d s — or tap/press A  ", sec);
        drawProgressBar(5, 192, 155, 6, ((seconds - sec) * 100) / seconds, 0x44CC44, 0x333333);
        drawButton(btnReady);
        
        // Highlight READY button with thick white border
        pros::screen::set_pen(0xFFFFFF);
        for (int i = 0; i < 5; i++) {
            pros::screen::draw_rect(btnReady.x0 - 5 + i, btnReady.y0 - 5 + i,
                                   btnReady.x1 + 5 - i, btnReady.y1 + 5 - i);
        }
        
        controller.print(1, 0, "%s %ds | A=Ready", ctrlMsg, sec);

        for (int tick = 0; tick < 20; tick++) {
            // Check touchscreen
            if (buttonHit(btnReady)) {
                drainTouch();
                pros::delay(300);
                return true;
            }
            // Check A button
            if (controller.get_digital_new_press(DIGITAL_A)) {
                pros::delay(300);
                return true;
            }
            pros::delay(50);
        }
    }
    return false;
}

// Wait for READY button with 60s countdown, auto-continue when timer expires
inline void waitForReady(int yPos, const char* message) {
    UIButton btnReady = {340, 200, 475, 235, 0x44CC44, "READY", ""};
    drainTouch();
    pros::screen::set_pen(0x44CC44);
    pros::screen::fill_rect(340, 200, 475, 235);
    pros::screen::set_pen(0xFFFFFF);
    pros::screen::print(TEXT_SMALL, 370, 211, "READY");
    
    // Highlight READY button with thick white border
    for (int i = 0; i < 5; i++) {
        pros::screen::draw_rect(btnReady.x0 - 5 + i, btnReady.y0 - 5 + i,
                               btnReady.x1 + 5 - i, btnReady.y1 + 5 - i);
    }

    bool rdy = false;
    for (int sec = 30; sec > 0 && !rdy; sec--) {
        pros::screen::set_pen(0xFFFFFF);
        pros::screen::print(TEXT_MEDIUM, 5, yPos,
            "%s in %d s — tap READY     ", message, sec);
        controller.print(1, 0, "%s %ds | A=Ready", message, sec);
        for (int tick = 0; tick < 20 && !rdy; tick++) {
            // Check touchscreen
            pros::screen_touch_status_s_t t = pros::screen::touch_status();
            if (t.touch_status == pros::E_TOUCH_PRESSED &&
                t.x >= 340 && t.x <= 475 && t.y >= 200 && t.y <= 235) {
                rdy = true;
            }
            // Check A button
            if (controller.get_digital_new_press(DIGITAL_A)) {
                rdy = true;
            }
            pros::delay(50);
        }
    }
    // Countdown expired — auto-continue (no longer wait indefinitely)
    pros::delay(300);
}

// ─── NUMERIC INPUT HELPER ─────────────────────────────────────────
// Get a decimal number from the user via brain touchscreen OR controller
// Supports button grid navigation: UP/DOWN/LEFT/RIGHT to navigate
// Controller buttons: UP/DN/L/R=Navigate | A=Select | B=Back
// Returns the entered value via reference; returns false if CANCEL/BACK was pressed
inline bool inputDecimal(const char* label, double minVal, double maxVal, double& outValue, int decimals = 2) {
    double currentValue = outValue;
    drainTouch();
    drainController();  // Clear any held buttons from calling function
    
    // Define button grid (4 adjustment buttons + 2 action buttons)
    UIButton btnInc    = {10,   75, 110, 115,  0x44CC44, "INC",  ""};
    UIButton btnDec    = {120,  75, 220, 115,  0xFF4444, "DEC",  ""};
    UIButton btnSmallI = {230,  75, 330, 115,  0x44CCFF, "+0.1", ""};
    UIButton btnSmallD = {340,  75, 440, 115,  0xFFCC44, "-0.1", ""};
    UIButton btnConfirm = {10, 135, 210, 175, 0x44CC44, "CONFIRM", ""};
    UIButton btnCancel  = {220, 135, 420, 175, 0xFF4444, "CANCEL", ""};
    
    // Button grid navigation (2 rows, 4 cols for adjustment; 2 cols for action)
    int selectedRow = 1, selectedCol = 0;  // Start at CONFIRM button
    uint32_t lastNavTime = 0;
    uint32_t lastButtonTime = 0;  // Debounce timer for A/B buttons
    bool inputDone = false;
    bool screenDirty = true;  // Dirty flag to minimize redraws
    
    // State tracking for button press detection (initialize to current state to avoid false positives)
    bool prevAButtonState = controller.get_digital(DIGITAL_A);
    bool prevBButtonState = controller.get_digital(DIGITAL_B);
    
    while (!inputDone) {
        // ─── SCREEN REDRAW (only when state changes) ───
        if (screenDirty) {
            pros::screen::erase();
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_MEDIUM, 5, 5, "Enter %s", label);
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_MEDIUM, 60, 25, "%.2f", currentValue);
            pros::screen::set_pen(0xAAAAAA);
            pros::screen::print(TEXT_SMALL, 5, 55, "Range: %.2f to %.2f", minVal, maxVal);
            
            // Draw all buttons
            drawButton(btnInc);
            drawButton(btnDec);
            drawButton(btnSmallI);
            drawButton(btnSmallD);
            drawButton(btnConfirm);
            drawButton(btnCancel);
            
            // Highlight selected button with thick white border
            uint32_t highlightColor = 0xFFFFFF;
            if (selectedRow == 0) {
                pros::screen::set_pen(highlightColor);
                UIButton* selectedBtn = nullptr;
                if (selectedCol == 0) selectedBtn = &btnInc;
                else if (selectedCol == 1) selectedBtn = &btnDec;
                else if (selectedCol == 2) selectedBtn = &btnSmallI;
                else if (selectedCol == 3) selectedBtn = &btnSmallD;
                
                if (selectedBtn) {
                    for (int i = 0; i < 5; i++) {
                        pros::screen::draw_rect(selectedBtn->x0 - 5 + i, selectedBtn->y0 - 5 + i,
                                               selectedBtn->x1 + 5 - i, selectedBtn->y1 + 5 - i);
                    }
                }
            } else if (selectedRow == 1) {
                pros::screen::set_pen(highlightColor);
                UIButton* selectedBtn = (selectedCol == 0) ? &btnConfirm : &btnCancel;
                for (int i = 0; i < 5; i++) {
                    pros::screen::draw_rect(selectedBtn->x0 - 5 + i, selectedBtn->y0 - 5 + i,
                                           selectedBtn->x1 + 5 - i, selectedBtn->y1 + 5 - i);
                }
            }
            
            // Help text
            pros::screen::set_pen(0x888888);
            pros::screen::print(TEXT_SMALL, 5, 205, "U/D/L/R=Navigate | A=Select | B=Back");
            
            screenDirty = false;  // Mark screen as clean
        }
        
        controller.print(0, 0, "Input: %s", label);
        controller.print(1, 0, "[%d,%d] Val=%.2f", selectedRow, selectedCol, currentValue);
        
        uint32_t now = pros::millis();
        
        // Handle controller navigation (with debounce)
        if (now - lastNavTime > 120) {  // 120ms debounce
            if (controller.get_digital(DIGITAL_UP)) {
                if (selectedRow != 0) {
                    selectedRow = 0;
                    // Adjust column if needed (top row has 4 buttons)
                    if (selectedCol > 3) selectedCol = 3;
                    screenDirty = true;
                }
                lastNavTime = now;
            } else if (controller.get_digital(DIGITAL_DOWN)) {
                if (selectedRow != 1) {
                    selectedRow = 1;
                    // Adjust column if needed (bottom row has 2 buttons)
                    if (selectedCol > 1) selectedCol = 1;
                    screenDirty = true;
                }
                lastNavTime = now;
            } else if (controller.get_digital(DIGITAL_LEFT)) {
                if (selectedCol != 0) {
                    selectedCol--;
                    screenDirty = true;
                }
                lastNavTime = now;
            } else if (controller.get_digital(DIGITAL_RIGHT)) {
                int maxCol = (selectedRow == 0) ? 3 : 1;
                if (selectedCol < maxCol) {
                    selectedCol++;
                    screenDirty = true;
                }
                lastNavTime = now;
            }
        }
        
        // Detect A button press using state transition with debounce (more reliable than get_digital_new_press)
        bool currAButtonState = controller.get_digital(DIGITAL_A);
        bool aButtonPressed = (!prevAButtonState && currAButtonState);
        
        if (aButtonPressed && (now - lastButtonTime > 80)) {  // 80ms debounce for button action
            if (selectedRow == 0) {
                if (selectedCol == 0) {
                    // INC button
                    currentValue += 0.5;
                    if (currentValue > maxVal) currentValue = maxVal;
                    screenDirty = true;
                } else if (selectedCol == 1) {
                    // DEC button
                    currentValue -= 0.5;
                    if (currentValue < minVal) currentValue = minVal;
                    screenDirty = true;
                } else if (selectedCol == 2) {
                    // +0.1 button
                    currentValue += 0.1;
                    if (currentValue > maxVal) currentValue = maxVal;
                    screenDirty = true;
                } else if (selectedCol == 3) {
                    // -0.1 button
                    currentValue -= 0.1;
                    if (currentValue < minVal) currentValue = minVal;
                    screenDirty = true;
                }
            } else if (selectedRow == 1) {
                if (selectedCol == 0) {
                    // CONFIRM button
                    outValue = currentValue;
                    pros::delay(300);  // Wait for button release
                    drainTouch();
                    drainController();  // Clear controller input state
                    return true;
                } else if (selectedCol == 1) {
                    // CANCEL button - don't save
                    pros::delay(300);  // Wait for button release
                    drainTouch();
                    drainController();  // Clear controller input state
                    return false;
                }
            }
            lastButtonTime = now;  // Update debounce timer
        }
        
        // Detect B button press using state transition
        bool currBButtonState = controller.get_digital(DIGITAL_B);
        bool bButtonPressed = (!prevBButtonState && currBButtonState);
        
        if (bButtonPressed && (now - lastButtonTime > 80)) {  // 80ms debounce for button action
            pros::delay(300);  // Wait for button release
            drainTouch();
            drainController();  // Clear controller input state
            return false;
        }
        
        // Update button states for next iteration
        prevAButtonState = currAButtonState;
        prevBButtonState = currBButtonState;
        
        // Handle touchscreen input
        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        if (t.touch_status == pros::E_TOUCH_PRESSED) {
            if (t.x >= btnInc.x0 && t.x <= btnInc.x1 && t.y >= btnInc.y0 && t.y <= btnInc.y1) {
                currentValue += 0.5;
                if (currentValue > maxVal) currentValue = maxVal;
                screenDirty = true;
                drainTouch();
            } else if (t.x >= btnDec.x0 && t.x <= btnDec.x1 && t.y >= btnDec.y0 && t.y <= btnDec.y1) {
                currentValue -= 0.5;
                if (currentValue < minVal) currentValue = minVal;
                screenDirty = true;
                drainTouch();
            } else if (t.x >= btnSmallI.x0 && t.x <= btnSmallI.x1 && t.y >= btnSmallI.y0 && t.y <= btnSmallI.y1) {
                currentValue += 0.1;
                if (currentValue > maxVal) currentValue = maxVal;
                screenDirty = true;
                drainTouch();
            } else if (t.x >= btnSmallD.x0 && t.x <= btnSmallD.x1 && t.y >= btnSmallD.y0 && t.y <= btnSmallD.y1) {
                currentValue -= 0.1;
                if (currentValue < minVal) currentValue = minVal;
                screenDirty = true;
                drainTouch();
            } else if (t.x >= btnConfirm.x0 && t.x <= btnConfirm.x1 && t.y >= btnConfirm.y0 && t.y <= btnConfirm.y1) {
                outValue = currentValue;
                pros::delay(300);  // Wait for touch release
                drainTouch();
                drainController();  // Clear controller input state
                return true;
            } else if (t.x >= btnCancel.x0 && t.x <= btnCancel.x1 && t.y >= btnCancel.y0 && t.y <= btnCancel.y1) {
                pros::delay(300);  // Wait for touch release
                drainTouch();
                drainController();  // Clear controller input state
                return false;
            }
        }
        
        pros::delay(30);  // Small delay for responsiveness
    }
    return false;
}

// ─── ROBOT HEALTH CHECK ───────────────────────────────────────────────────
// Displays battery voltage, capacity, motor temperatures and health recommendations
inline void robotHealthCheck() {
    bool viewing = true;
    uint32_t lastRefreshTime = 0;
    
    controller.print(0, 0, "Robot Health Check");
    controller.print(1, 0, "Tap screen or press B to exit");
    
    while (viewing) {
        uint32_t now = pros::millis();
        
        // Refresh data every 500ms
        if (now - lastRefreshTime > 500) {
            pros::screen::erase();
            
            // Get battery info
            int batteryVoltage = pros::battery::get_voltage();  // in mV
            int batteryCapacity = pros::battery::get_capacity();  // in %
            
            // Get motor temperatures (in Celsius)
            double tempL1 = L1.get_temperature();
            double tempL2 = L2.get_temperature();
            double tempL3 = L3.get_temperature();
            double tempR1 = R1.get_temperature();
            double tempR2 = R2.get_temperature();
            double tempR3 = R3.get_temperature();
            
            double maxMotorTemp = std::max({tempL1, tempL2, tempL3, tempR1, tempR2, tempR3});
            double avgMotorTemp = (tempL1 + tempL2 + tempL3 + tempR1 + tempR2 + tempR3) / 6.0;
            
            // Display header
            pros::screen::set_pen(0x44CC44);
            pros::screen::print(TEXT_MEDIUM, 5, 5, "=== ROBOT HEALTH CHECK ===");
            
            // Display battery info
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 25, "BATTERY:");
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 40, "Voltage: %d mV (%.1f V)", batteryVoltage, batteryVoltage / 1000.0);
            pros::screen::print(TEXT_SMALL, 5, 55, "Capacity: %d %%", batteryCapacity);
            
            // Display motor temperature info
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 75, "MOTOR TEMPS:");
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, 90, "Max:  %.1f°C  |  Avg: %.1f°C", maxMotorTemp, avgMotorTemp);
            pros::screen::print(TEXT_SMALL, 5, 105, "L: %.1f°C  %.1f°C  %.1f°C", tempL1, tempL2, tempL3);
            pros::screen::print(TEXT_SMALL, 5, 120, "R: %.1f°C  %.1f°C  %.1f°C", tempR1, tempR2, tempR3);
            
            // Display recommendations
            pros::screen::set_pen(0xFFFF00);
            pros::screen::print(TEXT_SMALL, 5, 140, "HEALTH STATUS:");
            pros::screen::set_pen(0xFFFFFF);
            
            bool healthyBattery = (batteryCapacity >= 50) && (batteryVoltage >= 12000);
            bool healthyMotors = (maxMotorTemp <= 45.0);
            bool safeForAuton = healthyBattery && healthyMotors;
            
            int yPos = 155;
            
            // Battery recommendation
            if (batteryCapacity < 30) {
                pros::screen::set_pen(0xFF4444);  // Red
                pros::screen::print(TEXT_SMALL, 5, yPos, "⚠ CRITICAL: Recharge battery NOW");
                yPos += 15;
            } else if (batteryCapacity < 50) {
                pros::screen::set_pen(0xFFCC44);  // Orange
                pros::screen::print(TEXT_SMALL, 5, yPos, "⚠ LOW: Recharge battery soon");
                yPos += 15;
            } else {
                pros::screen::set_pen(0x44CC44);  // Green
                pros::screen::print(TEXT_SMALL, 5, yPos, "✓ Battery: Good");
                yPos += 15;
            }
            
            // Motor temperature recommendation
            if (maxMotorTemp > 55.0) {
                pros::screen::set_pen(0xFF4444);  // Red
                pros::screen::print(TEXT_SMALL, 5, yPos, "⚠ CRITICAL: Cool down motors NOW");
                yPos += 15;
            } else if (maxMotorTemp > 45.0) {
                pros::screen::set_pen(0xFFCC44);  // Orange
                pros::screen::print(TEXT_SMALL, 5, yPos, "⚠ HOT: Allow motors to cool");
                yPos += 15;
            } else {
                pros::screen::set_pen(0x44CC44);  // Green
                pros::screen::print(TEXT_SMALL, 5, yPos, "✓ Motors: Cool");
                yPos += 15;
            }
            
            // Overall health status
            pros::screen::set_pen(0xFFFFFF);
            pros::screen::print(TEXT_SMALL, 5, yPos, "---");
            yPos += 15;
            if (safeForAuton) {
                pros::screen::set_pen(0x44CC44);  // Green
                pros::screen::print(TEXT_SMALL, 5, yPos, "✓ READY FOR AUTON");
            } else {
                pros::screen::set_pen(0xFF4444);  // Red
                pros::screen::print(TEXT_SMALL, 5, yPos, "✗ NOT READY - Address warnings above");
            }
            
            // Help text
            pros::screen::set_pen(0x888888);
            pros::screen::print(TEXT_SMALL, 5, 220, "Press B or tap to exit");
            
            lastRefreshTime = now;
        }
        
        // Handle exit
        if (controller.get_digital_new_press(DIGITAL_B)) {
            viewing = false;
            drainTouch();
        }
        
        // Handle touchscreen to exit
        pros::screen_touch_status_s_t t = pros::screen::touch_status();
        if (t.touch_status == pros::E_TOUCH_PRESSED) {
            viewing = false;
            drainTouch();
        }
        
        pros::delay(50);
    }
}
