
#include "main.h"
#include <string>

std::string alliance = "red";
std::string side = "left";
/*  
   SAFE, CLEAN, CRASH-PROOF AUTON SELECTOR
   ---------------------------------------
   - Single-touch polling per frame
   - Button + Switch classes rewritten
   - No V5 screen API misuse
   - No printf spam
   - Safe %d and .c_str() usage
*/

//////////////////////////////////////////////
// Base Button Class
//////////////////////////////////////////////

class Button {
public:
    int x, y, width, height;
    int x2, y2;
    pros::Color color;
    std::string text;

    Button(int leftX, int topY, int w, int h, pros::Color c, std::string t)
        : x(leftX), y(topY), width(w), height(h), color(c), text(t) {
        x2 = x + width;
        y2 = y + height;
    }

    // Unified click detection with passed-in touch status
    bool isClicked(const pros::screen_touch_status_s_t &status) const {
        return (status.touch_status != 0 &&
                status.x > x && status.x < x2 &&
                status.y > y && status.y < y2);
    }

    virtual void render(const pros::screen_touch_status_s_t &status) {
        bool pressed = isClicked(status);

        pros::Color fill = pressed ? pros::Color::white : color;
        pros::Color textColor = pressed ? pros::Color::black : pros::Color::white;

        pros::screen::set_pen(fill);
        pros::screen::fill_rect(x, y, x2, y2);

        pros::screen::set_pen(textColor);
        pros::screen::print(
            pros::E_TEXT_MEDIUM_CENTER,
            (x + x2) / 2,
            (y + y2) / 2,
            text.c_str()
        );
    }
};

//////////////////////////////////////////////
// Switch Button (toggles once per tap)
//////////////////////////////////////////////

class Switch : public Button {
public:
    pros::Color secondColor;
    std::string secondText;
    bool state = false;
    bool lastPressed = false;

    Switch(int leftX, int topY, int w, int h,
           pros::Color c1, std::string t1,
           pros::Color c2, std::string t2)
        : Button(leftX, topY, w, h, c1, t1),
          secondColor(c2), secondText(t2) {}

    void render(const pros::screen_touch_status_s_t &status) override {
        bool pressed = isClicked(status);

        // Toggle on rising edge
        if (pressed && !lastPressed) {
            state = !state;
            pros::delay(150);
        }
        lastPressed = pressed;

        pros::Color fill = state ? secondColor : color;
        std::string display = state ? secondText : text;

        pros::screen::set_pen(fill);
        pros::screen::fill_rect(x, y, x2, y2);

        pros::screen::set_pen(pros::Color::white);
        pros::screen::print(
            pros::E_TEXT_MEDIUM,
            x + 10,
            (y + y2) / 2,
            display.c_str()
        );
    }
};


//////////////////////////////////////////////
// AUTON SELECTOR FUNCTION
//////////////////////////////////////////////

void autonSelector() {

    // Create buttons
    Switch colorSwitch(10, 10, 150, 50,
                       pros::Color::red, "Red",
                       pros::Color::blue, "Blue");

    Switch sideSwitch(10, 70, 150, 50,
                      pros::Color::yellow_green, "Left",
                      pros::Color::medium_purple, "Right");

    Button confirmButton(200, 200, 200, 30,
                         pros::Color::green, "Confirm");

    Button upArrow(360, 60, 50, 50,
                   pros::Color::black, "▲");

    Button downArrow(360, 180, 50, 50,
                     pros::Color::black, "▼");



    pros::screen_touch_status_s_t touch;

    // Main menu loop
    while (true) {

        touch = pros::screen::touch_status();

        // Render UI
        colorSwitch.render(touch);
        sideSwitch.render(touch);
        confirmButton.render(touch);
        upArrow.render(touch);
        downArrow.render(touch);

        // Show auton number
        pros::screen::set_pen(pros::Color::white);
        pros::screen::print(
            pros::E_TEXT_LARGE_CENTER,
            5,
            "%s",
            alliance.c_str()
        );

        pros::screen_touch_status_s_t touch;

    while (!confirmButton.isClicked(touch)) {
        touch = pros::screen::touch_status();

        colorSwitch.render(touch);
        sideSwitch.render(touch);
        confirmButton.render(touch);

    // Save selection
        alliance = colorSwitch.state ? "blue" : "red";
        side = sideSwitch.state ? "right" : "left";

        pros::delay(20);
    }

        // Exit when confirmed
        if (confirmButton.isClicked(touch)) {
            pros::delay(300);
            break;
        }

        pros::delay(20);
    }

    // Clear screen + print final choice
    pros::screen::erase();
    pros::screen::print(
        pros::E_TEXT_MEDIUM,
        1,
        "Alliance: %s",
        alliance.c_str()
    );
    pros::screen::print(
        pros::E_TEXT_MEDIUM,
        2,
        "Side: %s",
        side.c_str()
    );
}