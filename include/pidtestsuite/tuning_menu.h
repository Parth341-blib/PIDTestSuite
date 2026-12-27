#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/brain_ui.h"
#include "pidtestsuite/imu_validation.h"
#include "pidtestsuite/angular_tuning.h"
#include "pidtestsuite/lateral_tuning.h"
#include "pidtestsuite/combined_validation.h"
#include "pidtestsuite/push_check.h"

// Leave a tool's results on screen for 10 s, or until A, B or a tap
inline void returnToMenuCountdown() {
    drainTouch();
    uint32_t startTime = pros::millis();
    int shownSec = -1;
    while (true) {
        int secLeft = 10 - (int)((pros::millis() - startTime) / 1000);
        if (secLeft <= 0) return;
        if (secLeft != shownSec) {
            pros::screen::set_pen(0xFFFFFF);
            uiPrint(TEXT_SMALL, 5, 223, "Returning to menu in %ds... | A, B or tap = now ", secLeft);
            controller.print(1, 0, "Menu in %ds | A=Skip | B=Back", secLeft);
            shownSec = secLeft;
        }
        bool skip = controller.get_digital_new_press(DIGITAL_A);
        skip = controller.get_digital_new_press(DIGITAL_B) || skip;
        if (skip || pros::screen::touch_status().touch_status == pros::E_TOUCH_PRESSED) {
            pros::delay(300);
            return;
        }
        pros::delay(50);
    }
}

inline void tuningMenu() {
    // 5 tools + EXIT in a 2-column grid, then PUSH CHECK across the bottom
    constexpr int NUM_BTNS = 7;
    UIButton btns[NUM_BTNS] = {
        { 10,  60, 230,  92, 0x4488FF, "1. IMU VALIDATION",      "" },
        {250,  60, 470,  92, 0xFF8800, "2. ANGULAR PID TUNING",  "" },
        { 10, 102, 230, 134, 0x44CC44, "3. LATERAL PID TUNING",  "" },
        {250, 102, 470, 134, 0xCC44FF, "4. COMBINED VALIDATION", "" },
        { 10, 144, 230, 176, 0x44FFCC, "5. HEALTH CHECK",        "" },
        {250, 144, 470, 176, 0xFF4444, "6. EXIT MENU",           "" },
        { 10, 186, 470, 218, 0x2266AA, "7. PUSH CHECK: push the robot by hand to test the odom pod", "" },
    };

    auto drawMenu = [&]() {
        pros::screen::erase();
        pros::screen::set_pen(0xFFFFFF);
        uiPrint(TEXT_MEDIUM, 5, 5, "=== TUNING & VALIDATION MENU ===");

        // Show current PID values from both controllers
        pros::screen::set_pen(0xFFFF00);
        uiPrint(TEXT_SMALL, 5, 26,
            "Angular: kP=%.2f kD=%.2f  |  Lateral: kP=%.2f kD=%.2f",
            angular_controller.kP, angular_controller.kD,
            lateral_controller.kP, lateral_controller.kD);
        pros::screen::set_pen(0xAAAAAA);
        uiPrint(TEXT_SMALL, 5, 41, "Tap a tool to run. You will return here when done.");

        drawButtonArray(btns, NUM_BTNS);

        pros::screen::set_pen(0x888888);
        uiPrint(TEXT_SMALL, 5, 224, "Logs go to the SD card. Copy final PIDs into drive.cpp.");
    };

    // Controller navigation state
    int selectedBtn = 0;  // Currently selected button (0-6)
    uint32_t lastNavTime = 0;
    bool screenDirty = true;  // Dirty flag to minimize redraws
    
    controller.print(0, 0, "Tuning Menu");
    controller.print(1, 0, "Navigate: U/D/L/R | A=Select | B=Exit");

    bool running = true;
    while (running) {
        // Wait for button selection
        int choice = -1;
        while (choice == -1) {
            // ─── SCREEN REDRAW (only when selection changes) ───
            if (screenDirty) {
                drawMenu();
                
                // Highlight selected button with a white border
                pros::screen::set_pen(0xFFFFFF);
                UIButton& selected = btns[selectedBtn];
                drawButtonHighlight(selected);
                
                screenDirty = false;  // Mark screen as clean
            }
            
            // Controller display (always update)
            controller.print(0, 0, "[%d] Tuning Menu", selectedBtn + 1);
            controller.print(1, 0, "Sel: %s", selectedBtn < 6 ? btns[selectedBtn].label1 : "PUSH CHECK");

            // Handle controller navigation (3x2 grid + bottom row)
            uint32_t now = pros::millis();
            if (now - lastNavTime > 120) {  // 120ms debounce
                int prevBtn = selectedBtn;
                if (controller.get_digital(DIGITAL_UP)) {
                    selectedBtn = (selectedBtn > 1) ? selectedBtn - 2 : selectedBtn;
                    lastNavTime = now;
                } else if (controller.get_digital(DIGITAL_DOWN)) {
                    selectedBtn = (selectedBtn < 4) ? selectedBtn + 2 : 6;
                    lastNavTime = now;
                } else if (controller.get_digital(DIGITAL_LEFT)) {
                    selectedBtn = (selectedBtn % 2 == 1) ? selectedBtn - 1 : selectedBtn;
                    lastNavTime = now;
                } else if (controller.get_digital(DIGITAL_RIGHT)) {
                    selectedBtn = (selectedBtn % 2 == 0 && selectedBtn < 6) ? selectedBtn + 1 : selectedBtn;
                    lastNavTime = now;
                }
                if (selectedBtn != prevBtn) {
                    screenDirty = true;
                }
            }
            
            // Handle A button (select)
            if (controller.get_digital_new_press(DIGITAL_A)) {
                choice = selectedBtn;
            }
            
            // Handle B button (exit)
            if (controller.get_digital_new_press(DIGITAL_B)) {
                choice = 5;  // EXIT (button index 5 is now the exit)
            }
            
            // Handle touchscreen
            int touchChoice = detectButtonPress(btns, NUM_BTNS);
            if (touchChoice != -1) {
                if (selectedBtn != touchChoice) {
                    selectedBtn = touchChoice;
                    screenDirty = true;
                }
                choice = touchChoice;
            }
            
            pros::delay(50);
        }
        pros::delay(300); // debounce

        switch (choice) {
            case 0:
                // IMU Validation
                controller.print(0, 0, "Running IMU Valid");
                validateIMU();
                returnToMenuCountdown();
                screenDirty = true;  // Refresh menu when returning
                break;

            case 1:
                // Angular PID Tuning
                controller.print(0, 0, "Running Angular");
                guidedAngularPIDTuning();
                returnToMenuCountdown();
                screenDirty = true;  // Refresh menu when returning
                break;

            case 2:
                // Lateral PID Tuning
                controller.print(0, 0, "Running Lateral");
                guidedLateralPIDTuning();
                returnToMenuCountdown();
                screenDirty = true;  // Refresh menu when returning
                break;

            case 3:
                // Combined PID Validation
                controller.print(0, 0, "Running Combined");
                combinedPIDValidation();
                returnToMenuCountdown();
                screenDirty = true;  // Refresh menu when returning
                break;

            case 4:
                // Robot Health Check
                controller.print(0, 0, "Running Health Check");
                robotHealthCheck();
                // Clear input state and reset menu
                drainTouch();
                screenDirty = true;  // Force menu redraw
                pros::delay(300);
                break;

            case 6:
                // Hand-push odom check (shows its own result, so no countdown)
                handPushCheck();
                controller.clear_line(0);
                screenDirty = true;
                pros::delay(300);
                break;

            case 5:
                // EXIT — show final PID values from both controllers
                running = false;
                pros::screen::erase();
                pros::screen::set_pen(0x44CC44);
                uiPrint(TEXT_MEDIUM, 5, 10, "=== CURRENT PID VALUES (in RAM) ===");
                pros::screen::set_pen(0xFFFF00);
                uiPrint(TEXT_MEDIUM, 5, 40,
                    "Angular:  kP = %.2f   kD = %.2f",
                    angular_controller.kP, angular_controller.kD);
                uiPrint(TEXT_MEDIUM, 5, 65,
                    "Lateral:  kP = %.2f   kD = %.2f",
                    lateral_controller.kP, lateral_controller.kD);
                pros::screen::set_pen(0xFFFFFF);
                uiPrint(TEXT_SMALL, 5, 100,
                    "Angular kD/kP ratio: %.1f   Lateral kD/kP ratio: %.1f",
                    angular_controller.kD / angular_controller.kP,
                    lateral_controller.kD / lateral_controller.kP);
                pros::screen::set_pen(0xFF8800);
                uiPrint(TEXT_SMALL, 5, 125,
                    "These values are in RAM only - lost on power cycle!");
                pros::screen::set_pen(0xFFFFFF);
                uiPrint(TEXT_SMALL, 5, 148,
                    "To keep them, update drive.cpp:");
                uiPrint(TEXT_SMALL, 5, 165,
                    "  angular_controller: kP=%.2f, kD=%.2f",
                    angular_controller.kP, angular_controller.kD);
                uiPrint(TEXT_SMALL, 5, 182,
                    "  lateral_controller: kP=%.2f, kD=%.2f",
                    lateral_controller.kP, lateral_controller.kD);
                uiPrint(TEXT_SMALL, 5, 202, "Menu closed. You can drive now.");
                controller.print(0, 0, "A:%.1f/%.1f L:%.1f/%.1f",
                    angular_controller.kP, angular_controller.kD,
                    lateral_controller.kP, lateral_controller.kD);
                controller.print(1, 0, "Update drive.cpp!");
                break;
        }
    }
}


inline void poseLogger(void*) {
    // Create filename using angular controller kP and kD values with random 4-digit counter
    int counter = 1000 + (rand() % 9000); // generates random 4-digit number (1000-9999)

    char filename[100];
    snprintf(filename, sizeof(filename), "/usd/pose_log_kP%.2f_kD%.2f_%04d.txt",
             angular_controller.kP, angular_controller.kD, counter);

    FILE* file = fopen(filename, "w");

    while (true) {

        lemlib::Pose current = chassis.getPose();

        fprintf(file, "%0.2f,%0.2f,%0.2f\n",
                current.x,
                current.y,
                current.theta);

        pros::delay(20);
    }

    fclose(file);
}
