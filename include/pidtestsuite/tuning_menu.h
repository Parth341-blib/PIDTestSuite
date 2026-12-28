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
            uiText(UI_SMALL, 10, 210, 460, UIAlign::CENTER, UI_GRAY, UI_BLACK, "tap to close  %d s", secLeft);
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
    // Six tools in a grid and EXIT below them. The order here is the number used in the
    // switch below; `grid` says where each one is on the screen.
    constexpr int NUM_BTNS = 7;
    const UIButton btns[NUM_BTNS] = {
        { 10,   4, 157,  90, UI_CARD, "IMU",    ICON_SENSOR, UI_BLUE},
        {167,   4, 313,  90, UI_CARD, "TURN",   ICON_TURN,   UI_AMBER},
        {323,   4, 470,  90, UI_CARD, "DRIVE",  ICON_DRIVE,  UI_GREEN},
        { 10,  98, 157, 184, UI_CARD, "PATH",   ICON_PATH,   0xB98CFF},
        {323,  98, 470, 184, UI_CARD, "HEALTH", ICON_HEALTH, UI_RED},
        {370, 192, 470, 235, UI_CARD, "EXIT"},
        {167,  98, 313, 184, UI_CARD, "PUSH",   ICON_PUSH,   0x35D0C8},
    };
    const int grid[3][3] = {{0, 1, 2}, {3, 6, 4}, {5, 5, 5}};
    const int columns[3] = {3, 3, 1};

    auto drawMenu = [&](int selected) {
        pros::screen::set_eraser(UI_BLACK);
        pros::screen::erase();
        for (int i = 0; i < NUM_BTNS; i++) drawButton(btns[i], i == selected);
        // The gains in use now
        uiText(UI_SMALL, 12, 203, 175, UIAlign::LEFT, UI_GRAY, UI_BLACK, "Turn %.2f / %.1f",
               angular_controller.kP, angular_controller.kD);
        uiText(UI_SMALL, 190, 203, 175, UIAlign::LEFT, UI_GRAY, UI_BLACK, "Drive %.2f / %.1f",
               lateral_controller.kP, lateral_controller.kD);
    };

    // Controller navigation state
    int row = 0, col = 0;
    int drawnBtn = -1;  // button drawn with the white border
    uint32_t lastNavTime = 0;
    bool screenDirty = true;  // the whole menu has to be drawn again
    
    controller.print(0, 0, "Tuning Menu");
    controller.print(1, 0, "Navigate: U/D/L/R | A=Select | B=Exit");

    bool running = true;
    while (running) {
        // Wait for button selection
        int choice = -1;
        while (choice == -1) {
            const int selectedBtn = grid[row][col];
            if (screenDirty) {
                drawMenu(selectedBtn);
                screenDirty = false;
            } else if (selectedBtn != drawnBtn) {
                drawButton(btns[drawnBtn]);
                drawButton(btns[selectedBtn], true);
            }
            drawnBtn = selectedBtn;

            controller.print(0, 0, "Tuning Menu    ");
            controller.print(1, 0, "A: %s      ", btns[selectedBtn].label);

            navigateButtons(row, col, columns, 3, lastNavTime);
            
            // Handle A button (select)
            if (controller.get_digital_new_press(DIGITAL_A)) {
                choice = grid[row][col];
            }
            
            // Handle B button (exit)
            if (controller.get_digital_new_press(DIGITAL_B)) {
                choice = 5;  // EXIT (button index 5 is now the exit)
            }
            
            // Handle touchscreen
            int touchChoice = detectButtonPress(btns, NUM_BTNS);
            if (touchChoice != -1) {
                for (int r = 0; r < 3; r++)
                    for (int c = 0; c < columns[r]; c++)
                        if (grid[r][c] == touchChoice) { row = r; col = c; }
                choice = touchChoice;
            }
            
            pros::delay(50);
        }
        pros::delay(300); // debounce

        switch (choice) {
            case 0:
                // IMU Validation
                controller.print(0, 0, "Running IMU Valid");
                if (validateIMU()) returnToMenuCountdown();
                screenDirty = true;  // Refresh menu when returning
                break;

            case 1:
                // Angular PID Tuning
                controller.print(0, 0, "Running Angular");
                if (guidedAngularPIDTuning()) returnToMenuCountdown();
                screenDirty = true;  // Refresh menu when returning
                break;

            case 2:
                // Lateral PID Tuning
                controller.print(0, 0, "Running Lateral");
                if (guidedLateralPIDTuning()) returnToMenuCountdown();
                screenDirty = true;  // Refresh menu when returning
                break;

            case 3:
                // Combined PID Validation
                controller.print(0, 0, "Running Combined");
                if (combinedPIDValidation()) returnToMenuCountdown();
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
                {
                    // The last 25 pixels stay free for the driving status row
                    uiScreen("Copy into drive.cpp");
                    char value[24];
                    const char* names[4] = {"Turn kP", "Turn kD", "Drive kP", "Drive kD"};
                    const double values[4] = {angular_controller.kP, angular_controller.kD,
                                              lateral_controller.kP, lateral_controller.kD};
                    for (int i = 0; i < 4; i++) {
                        int x = i % 2 ? 245 : 10, y = i < 2 ? 34 : 124;
                        snprintf(value, sizeof(value), "%.2f", values[i]);
                        uiValueBox(x, y, x + 225, y + 84, names[i], value);
                    }
                }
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
