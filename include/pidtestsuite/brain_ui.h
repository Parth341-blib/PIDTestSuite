#pragma once

#include "pidtestsuite/common.h"
#include "pidtestsuite/ui_font.h"
#include <algorithm>
#include <cstdarg>
#include <cstring>

// ─── LOOK ─────────────────────────────────────────────────────────
// Everything on the brain screen follows a few rules, so that it can be read at a glance
// while the robot moves:
//   - one big number or word per screen, and only the words needed to act on it
//   - color means something: green = go or good, red = stop or bad, amber = you need to do
//     something, blue = the robot's own suggestion, gray = everything else
//   - READY is always bottom right, SKIP is always bottom left
// Details that nobody can read on a moving robot go to the SD card log instead.
constexpr int SCREEN_W = 480;  // y = 0 is just below the VEX status bar
constexpr int SCREEN_H = 240;

constexpr uint32_t UI_BLACK = 0x000000;
constexpr uint32_t UI_WHITE = 0xFFFFFF;
constexpr uint32_t UI_GRAY  = 0x9AA5B4;  // labels
constexpr uint32_t UI_CARD  = 0x222A35;  // buttons and boxes
constexpr uint32_t UI_GREEN = 0x35C46A;
constexpr uint32_t UI_RED   = 0xF0484D;
constexpr uint32_t UI_AMBER = 0xFFB224;
constexpr uint32_t UI_BLUE  = 0x4C9DFF;

#define UI_DEG "\x7F"  // the font draws this as a degree sign

// The computer preview defines this to check the layout. It does nothing on the robot.
#ifndef UI_TEXT_DRAWN
#define UI_TEXT_DRAWN(boxX, boxY, boxW, boxH, inkX, inkW, back, text)
#endif

enum class UIAlign { LEFT, CENTER, RIGHT };

// Shared UI Button structure for V5 Brain touchscreen
struct UIButton {
    int16_t x0, y0, x1, y1;
    uint32_t color;
    const char* label;
    UIIcon icon = ICON_NONE;       // drawn above the label
    uint32_t iconColor = UI_WHITE;
};

// ─── DRAWING ──────────────────────────────────────────────────────

// Color between back and fore, for the smooth edges of letters. level is 0 to 3.
inline uint32_t uiBlend(uint32_t fore, uint32_t back, int level) {
    uint32_t mixed = 0;
    for (int shift = 0; shift <= 16; shift += 8) {
        int f = (fore >> shift) & 0xFF, b = (back >> shift) & 0xFF;
        mixed |= (uint32_t)((f * level + b * (3 - level)) / 3) << shift;
    }
    return mixed;
}

// A box of pixels that is built in memory and then shown in one go, so nothing blinks.
struct UICanvas {
    int x, y, w, h;
    uint32_t shades[4];

    static uint32_t* pixels() {
        static uint32_t buffer[SCREEN_W * 100];
        return buffer;
    }

    UICanvas(int x, int y, int w, int h, uint32_t fore, uint32_t back) : x(x), y(y), w(w), h(h) {
        this->w = std::min(w, SCREEN_W - x);
        this->h = std::min(std::min(h, SCREEN_H - y), 100);
        for (int i = 0; i < 4; i++) shades[i] = uiBlend(fore, back, i);
        std::fill(pixels(), pixels() + std::max(0, this->w * this->h), back);
    }
    // Copy a letter or icon from UI_PIXELS to (px, py) inside the box
    void stamp(int start, int iw, int ih, int px, int py) {
        int wordsPerRow = (iw + 15) / 16;
        for (int row = 0; row < ih; row++) {
            if (py + row < 0 || py + row >= h) continue;
            for (int col = 0; col < iw; col++) {
                int level = (UI_PIXELS[start + row * wordsPerRow + col / 16] >> (30 - 2 * (col % 16))) & 3;
                if (level && px + col >= 0 && px + col < w) pixels()[(py + row) * w + px + col] = shades[level];
            }
        }
    }
    void show() {
        if (w > 0 && h > 0) pros::screen::copy_area(x, y, x + w - 1, y + h - 1, pixels(), w);
    }
};

inline const UIGlyph* uiGlyph(const UIFont& font, char c) {
    for (int i = 0; i < font.count; i++)
        if (font.glyphs[i].code == (uint8_t)c) return &font.glyphs[i];
    if (c >= 'a' && c <= 'z') return uiGlyph(font, c - 32);  // big sizes have capitals only
    return nullptr;
}

inline int uiTextWidth(const UIFont& font, const char* text) {
    int width = 0;
    for (; *text; text++) {
        const UIGlyph* g = uiGlyph(font, *text);
        width += g ? g->advance : font.space;
    }
    return width;
}

// Height of the box that uiText() fills: capitals plus room for the tails of g, p and y,
// which the two big fonts do not have
inline int uiTextHeight(const UIFont& font) {
    return &font == &UI_LARGE || &font == &UI_HUGE ? font.height * 6 / 5 + 2 : font.height * 7 / 5 + 2;
}

// Print text in the box that starts at (x, y) and is w wide. The whole box is redrawn, so
// a shorter text always replaces a longer one. Text that is too wide uses a smaller font.
inline void uiText(const UIFont& font, int x, int y, int w, UIAlign align, uint32_t color, uint32_t back,
                   const char* fmt, ...) __attribute__((format(printf, 8, 9)));
inline void uiText(const UIFont& font, int x, int y, int w, UIAlign align, uint32_t color, uint32_t back,
                   const char* fmt, ...) {
    char text[96];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);

    const UIFont* fit = &font;
    if (fit == &UI_HUGE && uiTextWidth(*fit, text) > w) fit = &UI_LARGE;
    if (fit == &UI_LARGE && uiTextWidth(*fit, text) > w) fit = &UI_MEDIUM;
    if (fit == &UI_MEDIUM && uiTextWidth(*fit, text) > w) fit = &UI_SMALL;

    int height = uiTextHeight(font);
    int width = uiTextWidth(*fit, text);
    int start = align == UIAlign::LEFT ? 0 : align == UIAlign::CENTER ? (w - width) / 2 : w - width;
    UICanvas canvas(x, y, w, height, color, back);
    int px = start, top = height / 7 + (font.height - fit->height) / 2;
    for (const char* c = text; *c; c++) {
        const UIGlyph* g = uiGlyph(*fit, *c);
        if (g) canvas.stamp(g->start, g->w, g->h, px + g->left, top + g->top);
        px += g ? g->advance : fit->space;
    }
    canvas.show();
    UI_TEXT_DRAWN(x, y, w, height, x + start, width, back, text);
}

// size is UI_ICON_SMALL, UI_ICON_MEDIUM or UI_ICON_LARGE
inline void uiIcon(UIIcon icon, int size, int x, int y, uint32_t color, uint32_t back) {
    if (icon == ICON_NONE) return;
    const uint16_t* starts = size == UI_ICON_SMALL ? UI_ICONS_SMALL : size == UI_ICON_MEDIUM ? UI_ICONS_MEDIUM : UI_ICONS_LARGE;
    UICanvas canvas(x, y, size, size, color, back);
    canvas.stamp(starts[icon], size, size, 0, 0);
    canvas.show();
}

inline void uiFill(int x0, int y0, int x1, int y1, uint32_t color) {
    pros::screen::set_pen(color);
    pros::screen::fill_rect(x0, y0, x1, y1);
}

// Filled box with round corners. back is the color around it.
inline void uiBox(int x0, int y0, int x1, int y1, uint32_t color, uint32_t back = UI_BLACK, int radius = 8) {
    uiFill(x0, y0, x1, y1, color);
    for (int corner = 0; corner < 4; corner++) {
        bool right = corner & 1, bottom = corner & 2;
        UICanvas canvas(right ? x1 - radius + 1 : x0, bottom ? y1 - radius + 1 : y0, radius, radius, color, back);
        for (int row = 0; row < radius; row++) {
            for (int col = 0; col < radius; col++) {
                float dx = right ? col + 0.5f : radius - col - 0.5f;
                float dy = bottom ? row + 0.5f : radius - row - 0.5f;
                float inside = radius - std::sqrt(dx * dx + dy * dy) + 0.5f;
                int level = inside <= 0 ? 0 : inside >= 1 ? 3 : (int)(inside * 3 + 0.5f);
                UICanvas::pixels()[row * canvas.w + col] = canvas.shades[level];
            }
        }
        canvas.show();
    }
}

// ─── PARTS OF A SCREEN ────────────────────────────────────────────

// Start a new screen with a small title and, on the right, an optional short note.
inline void uiScreen(const char* title, const char* note = "") {
    pros::screen::set_eraser(UI_BLACK);
    pros::screen::erase();
    uiText(UI_SMALL, 10, 6, 230, UIAlign::LEFT, UI_GRAY, UI_BLACK, "%s", title);
    if (*note) uiText(UI_SMALL, 244, 6, 226, UIAlign::RIGHT, UI_GRAY, UI_BLACK, "%s", note);
}

// One dot per step: done dots are green or red, the current one is white.
// results[i] is 1 for good, 0 for bad and -1 for skipped or not run. current is -1 if none runs.
inline void uiDots(int count, int current, const int* results) {
    const int GAP = count > 7 ? 16 : 20;
    for (int i = 0; i < count; i++) {
        int x = SCREEN_W / 2 - (count - 1) * GAP / 2 + i * GAP;
        pros::screen::set_pen(i == current ? UI_WHITE : results[i] < 0 ? 0x3A4452
                              : results[i] ? UI_GREEN : UI_RED);
        pros::screen::fill_circle(x, 16, i == current ? 7 : 5);
    }
}

// Horizontal progress bar
inline void drawProgressBar(int x, int y, int w, int h, int pct, uint32_t color) {
    int filled = w * std::max(0, std::min(100, pct)) / 100;
    if (filled < w) uiFill(x + filled, y, x + w - 1, y + h - 1, UI_CARD);
    if (filled > 0) uiFill(x, y, x + filled - 1, y + h - 1, color);
}

// A box with a small gray label and one value, such as kP and 4.50
inline void uiValueBox(int x0, int y0, int x1, int y1, const char* label, const char* value,
                       uint32_t color = UI_WHITE, bool selected = false) {
    if (selected) uiBox(x0, y0, x1, y1, UI_WHITE);
    uiBox(x0 + (selected ? 3 : 0), y0 + (selected ? 3 : 0), x1 - (selected ? 3 : 0), y1 - (selected ? 3 : 0),
          UI_CARD, selected ? UI_WHITE : UI_BLACK, selected ? 6 : 8);
    uiText(UI_SMALL, x0 + 12, y0 + 7, x1 - x0 - 23, UIAlign::LEFT, UI_GRAY, UI_CARD, "%s", label);
    int height = uiTextHeight(UI_LARGE);
    int y = std::max(y0 + 7 + uiTextHeight(UI_SMALL), y0 + 27 + (y1 - y0 - 30 - height) / 2);
    uiText(UI_LARGE, x0 + 10, y, x1 - x0 - 19, UIAlign::CENTER, color, UI_CARD, "%s", value);
}

// The kP and kD boxes that every tuning screen uses
inline void uiGains(int y0, int y1, double kP, double kD, uint32_t kPColor = UI_WHITE, uint32_t kDColor = UI_WHITE) {
    char value[16];
    snprintf(value, sizeof(value), "%.2f", kP);
    uiValueBox(10, y0, 235, y1, "kP", value, kPColor);
    snprintf(value, sizeof(value), "%.2f", kD);
    uiValueBox(245, y0, 470, y1, "kD", value, kDColor);
}

// One status row at the bottom of the screen while driving. It leaves the rest of the
// screen alone, so the final PID values from the tuning menu stay readable.
inline void drawDriveStatus(double x, double y, double theta, double leftInches) {
    uiText(UI_SMALL, 10, 214, 115, UIAlign::LEFT, UI_GRAY, UI_BLACK, "X %.1f", x);
    uiText(UI_SMALL, 125, 214, 115, UIAlign::LEFT, UI_GRAY, UI_BLACK, "Y %.1f", y);
    uiText(UI_SMALL, 240, 214, 115, UIAlign::LEFT, UI_GRAY, UI_BLACK, "T %.0f" UI_DEG, theta);
    uiText(UI_SMALL, 355, 214, 115, UIAlign::RIGHT, UI_GRAY, UI_BLACK, "Left %.0f\"", leftInches);
}

// ─── BUTTONS ──────────────────────────────────────────────────────

// Draw a button. The one the controller has selected gets a white border.
inline void drawButton(const UIButton& b, bool selected = false) {
    if (selected) uiBox(b.x0, b.y0, b.x1, b.y1, UI_WHITE);
    int edge = selected ? 3 : 0;
    uiBox(b.x0 + edge, b.y0 + edge, b.x1 - edge, b.y1 - edge, b.color, selected ? UI_WHITE : UI_BLACK, 8 - edge);

    // Black text on light buttons, white on dark ones
    int red = (b.color >> 16) & 0xFF, green = (b.color >> 8) & 0xFF, blue = b.color & 0xFF;
    uint32_t ink = red * 299 + green * 587 + blue * 114 > 110000 ? UI_BLACK : UI_WHITE;

    // MEDIUM if the word fits, else SMALL
    int room = b.x1 - b.x0 - 13;
    const UIFont& font = uiTextWidth(UI_MEDIUM, b.label) <= room && b.y1 - b.y0 >= 38 ? UI_MEDIUM : UI_SMALL;
    int textH = uiTextHeight(font);
    int y = (b.y0 + b.y1 + 1 - textH) / 2;
    if (b.icon != ICON_NONE) {
        int top = (b.y0 + b.y1 + 1 - UI_ICON_MEDIUM - textH) / 2;
        uiIcon(b.icon, UI_ICON_MEDIUM, (b.x0 + b.x1 + 1 - UI_ICON_MEDIUM) / 2, top, b.iconColor, b.color);
        y = top + UI_ICON_MEDIUM + 2;
    }
    uiText(font, b.x0 + 7, y, room, UIAlign::CENTER, ink, b.color, "%s", b.label);
}

// Same place on every screen, and at opposite ends so they are not mixed up
inline const UIButton READY_BUTTON = {330, 184, 470, 232, UI_GREEN, "READY"};
inline const UIButton SKIP_BUTTON  = { 10, 184, 150, 232, UI_CARD, "SKIP"};

// Seconds left before the robot starts by itself, shown between SKIP and READY.
// Shows nothing if it waits for a person (0).
inline void drawAutoStart(int seconds) {
    if (seconds > 0) uiText(UI_SMALL, 160, 200, 160, UIAlign::CENTER, UI_GRAY, UI_BLACK, "auto %d s", seconds);
}

// Screen before a tool or a test starts: what to do, in one line, next to a big icon
inline void uiPrepare(const char* title, UIIcon icon, uint32_t color, const char* todo, const char* detail) {
    uiScreen(title);
    uiIcon(icon, UI_ICON_LARGE, 24, 62, color, UI_BLACK);
    uiText(UI_LARGE, 126, 58, 346, UIAlign::LEFT, UI_WHITE, UI_BLACK, "%s", todo);
    uiText(UI_SMALL, 128, 122, 344, UIAlign::LEFT, UI_GRAY, UI_BLACK, "%s", detail);
}

// While the robot moves: which step this is, and one big value to compare it with
inline void uiMoving(const char* title, const char* note, int count, int current, const int* results,
                     const char* value, const char* detail = "") {
    uiScreen(title, note);
    uiDots(count, current, results);
    uiText(UI_HUGE, 10, *detail ? 34 : 46, 460, UIAlign::CENTER, UI_WHITE, UI_BLACK, "%s", value);
    if (*detail) uiText(UI_MEDIUM, 10, 138, 460, UIAlign::CENTER, UI_GRAY, UI_BLACK, "%s", detail);
    uiText(UI_SMALL, 330, 200, 140, UIAlign::RIGHT, UI_AMBER, UI_BLACK, "hands off");
}

// ─── WHAT WENT WRONG IN A ROUND ───────────────────────────────────
// The choices after each tuning round. The tuners also use these numbers for single moves.
enum Verdict { OVERSHOOT, UNDERSHOOT, OSCILLATES, LOOKS_GOOD, EXIT_TUNER, VERDICT_COUNT };
inline const char* const VERDICT_WORDS[VERDICT_COUNT] = {
    "OVERSHOOT", "UNDERSHOOT", "OSCILLATES", "LOOKS GOOD", "EXIT"
};
inline const UIButton VERDICT_BUTTONS[VERDICT_COUNT] = {
    { 10, 128, 235, 176, UI_CARD, VERDICT_WORDS[OVERSHOOT]},
    {245, 128, 470, 176, UI_CARD, VERDICT_WORDS[UNDERSHOOT]},
    { 10, 184, 186, 232, UI_CARD, VERDICT_WORDS[OSCILLATES]},
    {195, 184, 377, 232, UI_CARD, VERDICT_WORDS[LOOKS_GOOD]},
    {386, 184, 470, 232, UI_CARD, VERDICT_WORDS[EXIT_TUNER]},
};
inline constexpr int VERDICT_COLUMNS[2] = {2, 3};  // buttons in each row

// Result of one move: the error on the left, what is next on the right
inline void uiStepResult(const char* error, const char* verdict, bool good, UIIcon nextIcon, const char* next) {
    uint32_t color = good ? UI_GREEN : UI_RED;
    uiText(UI_HUGE, 10, 38, 280, UIAlign::CENTER, color, UI_BLACK, "%s", error);
    // A small error with something else wrong, such as a wobble on the way, is a warning
    if (good && strcmp(verdict, VERDICT_WORDS[LOOKS_GOOD]) != 0) color = UI_AMBER;
    uiText(UI_MEDIUM, 10, 134, 280, UIAlign::CENTER, color, UI_BLACK, "%s", verdict);
    if (!next) return;
    uiBox(300, 42, 470, 172, UI_CARD);
    uiText(UI_SMALL, 312, 49, 146, UIAlign::LEFT, UI_GRAY, UI_CARD, "NEXT");
    uiIcon(nextIcon, UI_ICON_MEDIUM, 365, 72, UI_BLUE, UI_CARD);
    uiText(UI_MEDIUM, 306, 122, 158, UIAlign::CENTER, UI_WHITE, UI_CARD, "%s", next);
}

// The tuner's own pick is blue (green for LOOKS GOOD). The white border is what A selects.
inline void drawVerdictButton(int index, int suggested, int selected) {
    UIButton b = VERDICT_BUTTONS[index];
    if (index == suggested) b.color = index == LOOKS_GOOD ? UI_GREEN : UI_BLUE;
    drawButton(b, index == selected);
}

// Round result: average error, and whether it got better than the round before
inline void uiRoundResult(int round, int maxRounds, double error, double previous, const char* unit, bool good) {
    char title[24];
    snprintf(title, sizeof(title), "ROUND %d OF %d", round, maxRounds);
    uiScreen(title);
    char value[16];
    snprintf(value, sizeof(value), "%.1f%s", error, unit);
    uiText(UI_LARGE, 10, 38, 150, UIAlign::LEFT, good ? UI_GREEN : UI_RED, UI_BLACK, "%s", value);
    uiText(UI_SMALL, 12, 94, 148, UIAlign::LEFT, UI_GRAY, UI_BLACK, "average error");
    if (previous >= 0 && std::fabs(error - previous) >= 0.05) {
        bool better = error < previous;
        uiIcon(better ? ICON_DOWN : ICON_UP, UI_ICON_SMALL, 170, 55, better ? UI_GREEN : UI_RED, UI_BLACK);
    }
}
inline void uiRoundCountdown(const char* pick, int seconds) {
    uiText(UI_MEDIUM, 200, 46, 270, UIAlign::RIGHT, UI_WHITE, UI_BLACK, "%s?", pick);
    uiText(UI_SMALL, 200, 94, 270, UIAlign::RIGHT, UI_GRAY, UI_BLACK, "auto %d s", seconds);
}

// Between rounds: put the robot back, and see which way the gains moved
inline void uiNextRound(int round, double kP, double kD, double oldKP, double oldKD) {
    char title[24];
    snprintf(title, sizeof(title), "ROUND %d NEXT", round);
    uiScreen(title);
    uiIcon(ICON_TAPE, UI_ICON_SMALL, 262, 8, UI_AMBER, UI_BLACK);
    uiText(UI_SMALL, 286, 6, 184, UIAlign::RIGHT, UI_AMBER, UI_BLACK, "Put robot on tape");
    uiGains(42, 170, kP, kD);
    const double changes[2] = {kP - oldKP, kD - oldKD};
    for (int i = 0; i < 2; i++) {
        if (std::fabs(changes[i]) < 0.005) continue;
        uiIcon(changes[i] > 0 ? ICON_UP : ICON_DOWN, UI_ICON_SMALL, i ? 440 : 205, 52, UI_BLUE, UI_CARD);
    }
}

// End of a tuner
inline void uiTuningDone(const char* name, bool exited, double kP, double kD, double bestError, const char* unit) {
    char title[32];
    snprintf(title, sizeof(title), "%s %s", name, exited ? "NOT CHANGED" : "DONE");
    char note[32] = "";
    if (bestError >= 0) snprintf(note, sizeof(note), "best error %.1f%s", bestError, unit);
    uiScreen(title, note);
    uiGains(42, 164, kP, kD, exited ? UI_WHITE : UI_GREEN, exited ? UI_WHITE : UI_GREEN);
    if (!exited) uiText(UI_SMALL, 10, 176, 460, UIAlign::CENTER, UI_AMBER, UI_BLACK, "Copy these into drive.cpp");
}

// ─── PID VALUE SCREEN ─────────────────────────────────────────────
// Two boxes to edit, START, and RESET to undo the edits
inline const UIButton VALUE_BOX_1  = { 10,  42, 235, 164, UI_CARD, ""};
inline const UIButton VALUE_BOX_2  = {245,  42, 470, 164, UI_CARD, ""};
inline const UIButton START_BUTTON = {245, 184, 470, 232, UI_GREEN, "START"};
inline const UIButton RESET_BUTTON = { 10, 184, 235, 232, UI_CARD, "RESET"};

inline void drawValueScreen(const char* title, const char* label1, const char* value1,
                            const char* label2, const char* value2, int row, int col) {
    uiScreen(title, "tap to edit");
    uiValueBox(10, 42, 235, 164, label1, value1, UI_WHITE, row == 0 && col == 0);
    uiValueBox(245, 42, 470, 164, label2, value2, UI_WHITE, row == 0 && col == 1);
    drawButton(RESET_BUTTON, row == 1 && col == 0);
    drawButton(START_BUTTON, row == 1 && col == 1);
}

// Check if a button was tapped; returns true if hit
inline bool buttonHit(const UIButton& b) {
    pros::screen_touch_status_s_t t = pros::screen::touch_status();
    if (t.touch_status == pros::E_TOUCH_PRESSED) {
        return (t.x >= b.x0 && t.x <= b.x1 && t.y >= b.y0 && t.y <= b.y1);
    }
    return false;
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

// First screen of a tool: what to prepare, and a countdown to READY.
// Returns false if the person went back with B.
inline bool uiIntro(const char* title, UIIcon icon, const char* todo, const char* detail, int seconds) {
    uiPrepare(title, icon, UI_BLUE, todo, detail);
    drawButton(READY_BUTTON);
    drainTouch();
    controller.get_digital_new_press(DIGITAL_A);
    controller.get_digital_new_press(DIGITAL_B);

    uint32_t start = pros::millis();
    int shownSec = -1;
    while (true) {
        int secLeft = seconds - (int)((pros::millis() - start) / 1000);
        if (secLeft <= 0) return true;
        if (secLeft != shownSec) {
            drawAutoStart(secLeft);
            controller.print(1, 0, "A=Ready B=Back ");
            shownSec = secLeft;
        }
        if (controller.get_digital_new_press(DIGITAL_B)) return false;
        if (controller.get_digital_new_press(DIGITAL_A) || buttonHit(READY_BUTTON)) {
            drainTouch();
            pros::delay(300);  // time to take the hand away
            return true;
        }
        pros::delay(50);
    }
}

// Moves a selection with the controller's arrow buttons. columns[r] is how many buttons
// row r has. Returns true if the selection changed.
inline bool navigateButtons(int& row, int& col, const int* columns, int rows, uint32_t& lastNavTime) {
    if (pros::millis() - lastNavTime <= 120) return false;  // one step per 120 ms while held
    int newRow = row, newCol = col;
    if (controller.get_digital(DIGITAL_UP)) newRow = std::max(0, row - 1);
    else if (controller.get_digital(DIGITAL_DOWN)) newRow = std::min(rows - 1, row + 1);
    else if (controller.get_digital(DIGITAL_LEFT)) newCol = std::max(0, col - 1);
    else if (controller.get_digital(DIGITAL_RIGHT)) newCol = col + 1;
    else return false;
    lastNavTime = pros::millis();
    newCol = std::min(newCol, columns[newRow] - 1);
    bool changed = newRow != row || newCol != col;
    row = newRow;
    col = newCol;
    return changed;
}

// ─── NUMERIC INPUT HELPER ─────────────────────────────────────────
// Change a number with the touchscreen or the controller (arrows move, A selects, B cancels).
// Returns true and stores the number if it was saved.
inline bool inputDecimal(const char* label, double minVal, double maxVal, double& outValue) {
    constexpr int COUNT = 6;
    const double steps[4] = {-0.5, -0.1, 0.1, 0.5};
    const UIButton buttons[COUNT] = {
        { 10, 128, 118, 176, UI_CARD, "-0.5"},
        {127, 128, 235, 176, UI_CARD, "-0.1"},
        {245, 128, 353, 176, UI_CARD, "+0.1"},
        {362, 128, 470, 176, UI_CARD, "+0.5"},
        { 10, 184, 235, 232, UI_CARD, "CANCEL"},
        {245, 184, 470, 232, UI_GREEN, "SAVE"},
    };
    const int columns[2] = {4, 2};

    double value = outValue;
    int row = 1, col = 1;  // SAVE
    uint32_t lastNavTime = 0;
    drainTouch();
    drainController();
    controller.get_digital_new_press(DIGITAL_A);
    controller.get_digital_new_press(DIGITAL_B);

    char range[32];
    snprintf(range, sizeof(range), "%g to %g", minVal, maxVal);
    uiScreen(label, range);
    int drawnSelection = -1;
    bool valueChanged = true;

    while (true) {
        int selection = row * 4 + col;
        if (valueChanged) {
            uiText(UI_HUGE, 60, 34, 360, UIAlign::CENTER, UI_WHITE, UI_BLACK, "%.2f", value);
            valueChanged = false;
        }
        if (selection != drawnSelection) {
            for (int i = 0; i < COUNT; i++)
                if (drawnSelection < 0 || i == selection || i == drawnSelection) drawButton(buttons[i], i == selection);
            drawnSelection = selection;
        }
        controller.print(0, 0, "%s", label);
        controller.print(1, 0, "%.2f [%s]   ", value, buttons[selection].label);

        navigateButtons(row, col, columns, 2, lastNavTime);
        int pressed = detectButtonPress(buttons, COUNT);
        if (controller.get_digital_new_press(DIGITAL_A)) pressed = row * 4 + col;
        if (controller.get_digital_new_press(DIGITAL_B)) pressed = 4;

        if (pressed >= 0 && pressed < 4) {
            value = std::max(minVal, std::min(maxVal, value + steps[pressed]));
            valueChanged = true;
            drainTouch();
        } else if (pressed >= 4) {
            if (pressed == 5) outValue = value;
            pros::delay(300);  // time to take the hand away
            drainTouch();
            drainController();
            return pressed == 5;
        }
        pros::delay(30);
    }
}

// Shows two values to edit, then START. Used before a tool runs.
//   valueText(i, text, size)  writes value i (0 or 1) into text
//   edit(i)                   lets the person change value i
//   reset()                   goes back to the values from before any edits
// Returns true for START and false if the person went back with B.
template <typename ValueText, typename Edit, typename Reset>
inline bool uiValueScreen(const char* title, const char* label1, const char* label2,
                          ValueText valueText, Edit edit, Reset reset) {
    const UIButton touchAreas[4] = {VALUE_BOX_1, VALUE_BOX_2, RESET_BUTTON, START_BUTTON};
    const int columns[2] = {2, 2};
    int row = 1, col = 1;  // START
    uint32_t lastNavTime = 0;
    bool dirty = true;
    drainTouch();
    controller.get_digital_new_press(DIGITAL_A);
    controller.get_digital_new_press(DIGITAL_B);
    controller.get_digital_new_press(DIGITAL_X);

    while (true) {
        if (dirty) {
            char value1[24], value2[24];
            valueText(0, value1, sizeof(value1));
            valueText(1, value2, sizeof(value2));
            drawValueScreen(title, label1, value1, label2, value2, row, col);
            controller.print(0, 0, "%s", title);
            controller.print(1, 0, "A=Pick X=Reset ");
            dirty = false;
        }
        if (navigateButtons(row, col, columns, 2, lastNavTime)) dirty = true;

        int pressed = detectButtonPress(touchAreas, 4);
        if (controller.get_digital_new_press(DIGITAL_A)) pressed = row * 2 + col;
        if (controller.get_digital_new_press(DIGITAL_X)) pressed = 2;
        if (controller.get_digital_new_press(DIGITAL_B)) {
            drainTouch();
            return false;
        }
        if (pressed >= 0) {
            drainTouch();
            if (pressed == 3) {
                drainController();
                return true;
            }
            if (pressed == 2) reset();
            else edit(pressed);
            dirty = true;
        }
        pros::delay(30);
    }
}

// ─── ROBOT HEALTH CHECK ───────────────────────────────────────────────────
// Battery and hottest motor, until B or a tap
inline void robotHealthCheck() {
    uiScreen("HEALTH", "tap to close");
    controller.print(0, 0, "Robot Health Check");
    controller.print(1, 0, "B = close");
    uint32_t lastRefreshTime = 0;

    while (true) {
        uint32_t now = pros::millis();
        if (lastRefreshTime == 0 || now - lastRefreshTime > 500) {
            lastRefreshTime = now;
            double volts = pros::battery::get_voltage() / 1000.0;
            int percent = (int)pros::battery::get_capacity();
            double hottest = std::max({L1.get_temperature(), L2.get_temperature(), L3.get_temperature(),
                                       R1.get_temperature(), R2.get_temperature(), R3.get_temperature()});

            bool goodBattery = percent >= 50 && volts >= 12.0;
            bool goodMotors = hottest <= 45.0;
            uint32_t batteryColor = goodBattery ? UI_GREEN : percent < 30 ? UI_RED : UI_AMBER;
            uint32_t motorColor = goodMotors ? UI_GREEN : hottest > 55.0 ? UI_RED : UI_AMBER;

            char value[16], label[32];
            snprintf(value, sizeof(value), "%d%%", percent);
            snprintf(label, sizeof(label), "Battery  %.1f V", volts);
            uiValueBox(10, 42, 235, 164, label, value, batteryColor);
            snprintf(value, sizeof(value), "%.0f" UI_DEG, hottest);
            uiValueBox(245, 42, 470, 164, "Hottest motor", value, motorColor);

            bool ready = goodBattery && goodMotors;
            uiText(UI_MEDIUM, 10, 182, 460, UIAlign::CENTER, ready ? UI_GREEN : goodBattery ? motorColor : batteryColor,
                   UI_BLACK, "%s", ready ? "GOOD TO GO" : goodMotors ? "CHARGE THE BATTERY"
                                 : goodBattery ? "LET THE MOTORS COOL" : "CHARGE AND COOL DOWN");
        }

        if (controller.get_digital_new_press(DIGITAL_B) ||
            pros::screen::touch_status().touch_status == pros::E_TOUCH_PRESSED) {
            drainTouch();
            return;
        }
        pros::delay(50);
    }
}
