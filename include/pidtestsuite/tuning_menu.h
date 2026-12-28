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
            drawCountdownButton("DONE", secLeft);  // any tap closes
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
    // Two columns and PUSH CHECK across the bottom, in the order of the switch below
    constexpr int NUM_BTNS = 7;
    const UIButton btns[NUM_BTNS] = {
        { 10,  44, 235,  86, UI_BLUE,   "1. IMU"},
        {245,  44, 470,  86, UI_ORANGE, "2. ANGULAR"},
        { 10,  93, 235, 135, UI_GREEN,  "3. LATERAL"},
        {245,  93, 470, 135, 0xCC44FF,  "4. PATH"},
        { 10, 142, 235, 184, 0x44FFCC,  "5. HEALTH"},
        {245, 142, 470, 184, UI_RED,    "6. EXIT"},
        { 10, 191, 470, 233, 0x2266AA,  "7. PUSH CHECK"},
    };
    const int columns[4] = {2, 2, 2, 1};

    auto drawMenu = [&](int selected) {
        uiScreen("TUNING MENU");
        for (int i = 0; i < NUM_BTNS; i++) drawButton(btns[i], i == selected);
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
            const int selectedBtn = row * 2 + col;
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

            navigateButtons(row, col, columns, 4, lastNavTime);
            
            // Handle A button (select)
            if (controller.get_digital_new_press(DIGITAL_A)) {
                choice = row * 2 + col;
            }
            
            // Handle B button (exit)
            if (controller.get_digital_new_press(DIGITAL_B)) {
                choice = 5;  // EXIT (button index 5 is now the exit)
            }
            
            // Handle touchscreen
            int touchChoice = detectButtonPress(btns, NUM_BTNS);
            if (touchChoice != -1) {
                row = touchChoice / 2;
                col = touchChoice % 2;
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
                    // The bottom row stays free for the driving status
                    uiScreen("COPY INTO drive.cpp", UI_ORANGE);
                    uiText(UI_MEDIUM, 10, 68, 119, UIAlign::LEFT, UI_WHITE, UI_BLACK, "ANGULAR");
                    uiText(UI_LARGE, 150, 62, 320, UIAlign::RIGHT, UI_WHITE, UI_BLACK, "%.2f/%.2f",
                           angular_controller.kP, angular_controller.kD);
                    uiText(UI_MEDIUM, 10, 132, 119, UIAlign::LEFT, UI_WHITE, UI_BLACK, "LATERAL");
                    uiText(UI_LARGE, 150, 126, 320, UIAlign::RIGHT, UI_WHITE, UI_BLACK, "%.2f/%.2f",
                           lateral_controller.kP, lateral_controller.kD);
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
