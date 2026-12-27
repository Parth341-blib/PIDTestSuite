#pragma once

#include "pidtestsuite/common.h"
#include <algorithm>
#include <cstdarg>
#include <cstring>

// Shared UI Button structure for V5 Brain touchscreen
struct UIButton {
    int16_t x0, y0, x1, y1;
    uint32_t color;
    const char* label1;
    const char* label2;
};

// ─── TEXT ─────────────────────────────────────────────────────────
// A program can draw on 480 x 240 pixels. y = 0 is just below the VEX status bar.
constexpr int SCREEN_W = 480;
constexpr int SCREEN_H = 240;
constexpr int TEXT_SMALL_H = 15;   // small text: 62 characters fit from x = 5
constexpr int TEXT_MEDIUM_H = 20;  // medium text: 47 characters fit from x = 5

inline int textHeight(pros::text_format_e_t size) {
    return size == TEXT_SMALL ? TEXT_SMALL_H : TEXT_MEDIUM_H;
}

inline int textWidth(pros::text_format_e_t size, int characters) {
    return size == TEXT_SMALL ? (characters * 15 + 1) / 2 : characters * 10;
}

// Print text after clearing the space it needs, so new text never mixes with old.
// Text that is too long for the screen ends in ".." instead of being cut mid-letter.
// Use plain ASCII: the brain's font may not have dashes, degree signs or check marks.
inline void uiPrint(pros::text_format_e_t size, int x, int y, const char* fmt, ...)
    __attribute__((format(printf, 4, 5)));
inline void uiPrint(pros::text_format_e_t size, int x, int y, const char* fmt, ...) {
    char text[128];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);

    int length = (int)strlen(text);
    while (length > 0 && text[length - 1] == ' ' && x + textWidth(size, length) > SCREEN_W) text[--length] = 0;
    if (x + textWidth(size, length) > SCREEN_W) {
        while (length > 2 && x + textWidth(size, length) > SCREEN_W) length--;
        text[length] = 0;
        text[length - 1] = text[length - 2] = '.';
    }
    if (length == 0) return;
    pros::screen::erase_rect(x, y, x + textWidth(size, length) - 1, y + textHeight(size) - 1);
    pros::screen::print(size, x, y, "%s", text);
}

// Clear a whole row. Use before a line whose length changes from one update to the next.
inline void clearRow(pros::text_format_e_t size, int y) {
    pros::screen::erase_rect(0, y, SCREEN_W - 1, y + textHeight(size) - 1);
}

// Print small text over as many rows as it needs, breaking between words.
// Returns the y position below the last row.
inline int uiPrintWrapped(int x, int y, const char* text) {
    const int perRow = (SCREEN_W - x) * 2 / 15;
    while (*text) {
        int length = (int)strlen(text);
        int take = length;
        if (length > perRow) {
            take = perRow;
            while (take > 0 && text[take] != ' ') take--;
            if (take == 0) take = perRow;
        }
        uiPrint(TEXT_SMALL, x, y, "%.*s", take, text);
        y += TEXT_SMALL_H;
        text += take;
        while (*text == ' ') text++;
    }
    return y;
}

// One status row at the bottom of the screen while driving. It leaves the rest of the
// screen alone, so the final PID values from the tuning menu stay readable.
inline void drawDriveStatus(double x, double y, double theta, double leftInches) {
    pros::screen::set_pen(0xFFFFFF);
    uiPrint(TEXT_SMALL, 5, 223, "X:%7.2f  Y:%7.2f  T:%7.2f  Left dist:%6.1f in ", x, y, theta, leftInches);
}

// ─── BUTTONS ──────────────────────────────────────────────────────

// Draw a single button. The label is centered, on two lines if the button is tall
// enough or if one line would be too wide.
inline void drawButton(const UIButton& b) {
    pros::screen::set_pen(b.color);
    pros::screen::fill_rect(b.x0, b.y0, b.x1, b.y1);

    const char* first = b.label1 ? b.label1 : "";
    const char* second = b.label2 ? b.label2 : "";
    while (*first == ' ') first++;
    while (*second == ' ') second++;
    char lines[2][64];
    int count = 1;
    if (!*second) {
        snprintf(lines[0], sizeof(lines[0]), "%s", first);
    } else if (b.y1 - b.y0 >= 2 * TEXT_SMALL_H + 8 ||
               textWidth(TEXT_SMALL, (int)(strlen(first) + 1 + strlen(second))) > b.x1 - b.x0 - 8) {
        snprintf(lines[0], sizeof(lines[0]), "%s", first);
        snprintf(lines[1], sizeof(lines[1]), "%s", second);
        count = 2;
    } else {
        snprintf(lines[0], sizeof(lines[0]), "%s %s", first, second);
    }

    // Black text on light buttons, white on dark ones
    int red = (b.color >> 16) & 0xFF, green = (b.color >> 8) & 0xFF, blue = b.color & 0xFF;
    pros::screen::set_pen(red * 299 + green * 587 + blue * 114 > 128000 ? 0x000000 : 0xFFFFFF);
    // The brain fills the space behind text, so match it to the button
    pros::screen::set_eraser(b.color);
    int y = (b.y0 + b.y1 + 1 - count * TEXT_SMALL_H) / 2;
    for (int i = 0; i < count; i++) {
        int x = (b.x0 + b.x1 + 1 - textWidth(TEXT_SMALL, (int)strlen(lines[i]))) / 2;
        pros::screen::print(TEXT_SMALL, x, y + i * TEXT_SMALL_H, "%s", lines[i]);
    }
    pros::screen::set_eraser(0x000000);
}

// Mark the button the controller has selected. The border is inside the button,
// so drawing the button again removes it and it never covers anything else.
inline void drawButtonHighlight(const UIButton& b) {
    pros::screen::set_pen(0xFFFFFF);
    for (int i = 0; i < 3; i++) pros::screen::draw_rect(b.x0 + i, b.y0 + i, b.x1 - i, b.y1 - i);
    pros::screen::set_pen(0x000000);
    pros::screen::draw_rect(b.x0 + 3, b.y0 + 3, b.x1 - 3, b.y1 - 3);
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
        uiPrint(TEXT_SMALL, 5, 175,
            "  Auto-start in %d s - tap READY or press A  ", sec);
        drawProgressBar(5, 192, 155, 6, ((seconds - sec) * 100) / seconds, 0x44CC44, 0x333333);
        drawButton(btnReady);
        
        // Highlight READY button with a white border
        drawButtonHighlight(btnReady);
        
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

// Wait for READY button with 30s countdown, auto-continue when timer expires
inline void waitForReady(int yPos, const char* message) {
    UIButton btnReady = {340, 200, 475, 235, 0x44CC44, "READY", ""};
    drainTouch();
    drawButton(btnReady);
    
    // Highlight READY button with a white border
    drawButtonHighlight(btnReady);

    bool rdy = false;
    for (int sec = 30; sec > 0 && !rdy; sec--) {
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, yPos,
            "%s in %d s - tap READY     ", message, sec);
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
            uiPrint(TEXT_MEDIUM, 5, 5, "Enter %s", label);
            pros::screen::set_pen(0xFFFF00);
            uiPrint(TEXT_MEDIUM, 60, 28, "%.2f", currentValue);
            pros::screen::set_pen(0xAAAAAA);
            uiPrint(TEXT_SMALL, 5, 55, "Range: %.2f to %.2f", minVal, maxVal);
            
            // Draw all buttons
            drawButton(btnInc);
            drawButton(btnDec);
            drawButton(btnSmallI);
            drawButton(btnSmallD);
            drawButton(btnConfirm);
            drawButton(btnCancel);
            
            // Highlight selected button with a white border
            if (selectedRow == 0) {
                UIButton* selectedBtn = nullptr;
                if (selectedCol == 0) selectedBtn = &btnInc;
                else if (selectedCol == 1) selectedBtn = &btnDec;
                else if (selectedCol == 2) selectedBtn = &btnSmallI;
                else if (selectedCol == 3) selectedBtn = &btnSmallD;
                
                if (selectedBtn) {
                    drawButtonHighlight(*selectedBtn);
                }
            } else if (selectedRow == 1) {
                UIButton* selectedBtn = (selectedCol == 0) ? &btnConfirm : &btnCancel;
                drawButtonHighlight(*selectedBtn);
            }
            
            // Help text
            pros::screen::set_pen(0x888888);
            uiPrint(TEXT_SMALL, 5, 205, "U/D/L/R=Navigate | A=Select | B=Back");
            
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
    
    // Labels are drawn once. Only the values are redrawn, so the screen does not blink.
    pros::screen::erase();
    pros::screen::set_pen(0x44CC44);
    uiPrint(TEXT_MEDIUM, 5, 5, "=== ROBOT HEALTH CHECK ===");
    pros::screen::set_pen(0xFFFF00);
    uiPrint(TEXT_SMALL, 5, 28, "BATTERY:");
    uiPrint(TEXT_SMALL, 5, 76, "MOTOR TEMPS:");
    uiPrint(TEXT_SMALL, 5, 139, "HEALTH STATUS:");
    pros::screen::set_pen(0x888888);
    uiPrint(TEXT_SMALL, 5, 220, "Press B or tap to exit");

    controller.print(0, 0, "Robot Health Check");
    controller.print(1, 0, "Tap screen or press B to exit");
    
    while (viewing) {
        uint32_t now = pros::millis();
        
        // Refresh data every 500ms
        if (now - lastRefreshTime > 500) {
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
            
            pros::screen::set_pen(0xFFFFFF);
            uiPrint(TEXT_SMALL, 5, 43, "Voltage: %d mV (%.1f V)   ", batteryVoltage, batteryVoltage / 1000.0);
            uiPrint(TEXT_SMALL, 5, 58, "Capacity: %d %%   ", batteryCapacity);
            uiPrint(TEXT_SMALL, 5, 91, "Max: %.1f C  |  Avg: %.1f C   ", maxMotorTemp, avgMotorTemp);
            uiPrint(TEXT_SMALL, 5, 106, "L: %.1f C  %.1f C  %.1f C   ", tempL1, tempL2, tempL3);
            uiPrint(TEXT_SMALL, 5, 121, "R: %.1f C  %.1f C  %.1f C   ", tempR1, tempR2, tempR3);
            
            bool healthyBattery = (batteryCapacity >= 50) && (batteryVoltage >= 12000);
            bool healthyMotors = (maxMotorTemp <= 45.0);
            bool safeForAuton = healthyBattery && healthyMotors;
            
            // Battery recommendation
            clearRow(TEXT_SMALL, 154);
            if (batteryCapacity < 30) {
                pros::screen::set_pen(0xFF4444);  // Red
                uiPrint(TEXT_SMALL, 5, 154, "Battery: CRITICAL - recharge NOW");
            } else if (!healthyBattery) {
                pros::screen::set_pen(0xFFCC44);  // Orange
                uiPrint(TEXT_SMALL, 5, 154, "Battery: LOW - recharge soon");
            } else {
                pros::screen::set_pen(0x44CC44);  // Green
                uiPrint(TEXT_SMALL, 5, 154, "Battery: Good");
            }
            
            // Motor temperature recommendation
            clearRow(TEXT_SMALL, 169);
            if (maxMotorTemp > 55.0) {
                pros::screen::set_pen(0xFF4444);  // Red
                uiPrint(TEXT_SMALL, 5, 169, "Motors: CRITICAL - cool down NOW");
            } else if (!healthyMotors) {
                pros::screen::set_pen(0xFFCC44);  // Orange
                uiPrint(TEXT_SMALL, 5, 169, "Motors: HOT - let them cool");
            } else {
                pros::screen::set_pen(0x44CC44);  // Green
                uiPrint(TEXT_SMALL, 5, 169, "Motors: Cool");
            }
            
            // Overall health status
            clearRow(TEXT_MEDIUM, 190);
            if (safeForAuton) {
                pros::screen::set_pen(0x44CC44);  // Green
                uiPrint(TEXT_MEDIUM, 5, 190, "READY FOR AUTON");
            } else {
                pros::screen::set_pen(0xFF4444);  // Red
                uiPrint(TEXT_MEDIUM, 5, 190, "NOT READY - see warnings above");
            }
            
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
