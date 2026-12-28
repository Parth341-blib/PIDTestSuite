// Shows the tuner's brain screens on a computer. See README.md.
//   brain-preview shots <folder>   save a picture of every screen and check the layout
//   brain-preview live [port]      use the screens in a web browser
// "make web" compiles this file into a web page instead, which needs neither.
#include "pidtestsuite/tuning_menu.h"
#include "screen.h"

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <thread>
#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#else
#include <arpa/inet.h>
#include <csignal>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

// ─── THE PRETEND ROBOT ──────────────────────────────────────────────────────
pros::Controller controller(pros::E_CONTROLLER_MASTER);
lemlib::Chassis chassis;
pros::IMU imu;
pros::Motor L1, L2, L3, R1, R2, R3;
pros::Rotation verticalEncoder;
pros::MotorGroup leftMotors, rightMotors;
lemlib::Drivetrain drivetrain{&leftMotors, &rightMotors, 11, 3.25f, 450};
lemlib::TrackingWheel verticalTrackingWheel;
lemlib::ControllerSettings lateral_controller{5.5f, 0, 22};
lemlib::ControllerSettings angular_controller{4.5f, 0, 16};

namespace {

struct Robot {
    int batteryMv = 12650, batteryPct = 86;
    double motorTemp = 31;
    float turnError = 0.6f, driveError = 0.4f;  // how far from the target a move ends
    double imuOffset = 0.02;
    double imuDrift = 0;  // degrees per second
    bool pushed = false, podStuck = false, motorsUnplugged = false;  // hand-push check: robot is rolled back and forth
} robot;

bool live = false;
std::atomic<uint32_t> clockMs{0};
std::recursive_mutex lock;  // live mode: the web page and the tuner run on two threads

struct Touch { bool down = false; int x = 0, y = 0; uint32_t since = 0; int presses = 0, releases = 0; } touch;
std::map<int, bool> held, seen;
std::string controllerLines[3];

lemlib::Pose from, to;
uint32_t moveStart = 0, moveMs = 0;

void press(int button, bool down) { held[button] = down; if (!down) seen[button] = false; }
void touchAt(int x, int y, bool down) {
    if (down && !touch.down) { touch.since = clockMs; touch.presses++; }
    if (!down && touch.down) touch.releases++;
    if (down) { touch.x = x; touch.y = y; }
    touch.down = down;
}

void startMove(lemlib::Pose target, bool async) {
    from = chassis.getPose();
    to = target;
    moveStart = pros::millis();
    moveMs = 1200;
    if (!async) chassis.waitUntilDone();
}

std::function<void()> onTick;  // shots mode: plays the operator

}  // namespace

uint32_t pros::millis() { return clockMs; }
void pros::delay(uint32_t ms) {
    if (live) {
#ifdef __EMSCRIPTEN__
        emscripten_sleep(ms);  // lets the page redraw and handle clicks
        clockMs = (uint32_t)emscripten_get_now();
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(ms));
        clockMs += ms;
#endif
        return;
    }
    for (uint32_t left = ms; left > 0;) {
        uint32_t step = std::min<uint32_t>(left, 10);
        clockMs += step;
        left -= step;
        if (onTick) onTick();
    }
}
int pros::battery::get_voltage() { return robot.batteryMv; }
double pros::battery::get_capacity() { return robot.batteryPct; }
double pros::Motor::get_temperature() const { return robot.motorTemp; }
double pros::IMU::get_heading() const { return std::fmod(chassis.getPose().theta + robot.imuOffset + robot.imuDrift * clockMs / 1000 + 360.0, 360.0); }
static double pushedInches() { return robot.pushed ? 20 * std::sin(clockMs / 1500.0) : 0; }
std::vector<double> pros::MotorGroup::get_position_all() const {
    if (robot.motorsUnplugged) return {INFINITY, INFINITY, INFINITY};
    double degrees = pushedInches() / (M_PI * 3.25) * (600.0 / 450) * 360;
    return {degrees, degrees, degrees};
}
float lemlib::TrackingWheel::getDistanceTraveled() { return robot.podStuck ? 0 : (float)pushedInches(); }
int pros::Rotation::get_position() const { return (int)(chassis.getPose().y / (M_PI * 2.75) * 36000); }

pros::screen_touch_status_s_t pros::screen::touch_status() {
    std::lock_guard<std::recursive_mutex> g(lock);
    // The brain reports PRESSED first and HELD while the finger stays down.
    last_touch_e_t s = !touch.down ? E_TOUCH_RELEASED : clockMs - touch.since < 250 ? E_TOUCH_PRESSED : E_TOUCH_HELD;
    return {s, (int16_t)touch.x, (int16_t)touch.y, touch.presses, touch.releases};
}
bool pros::Controller::get_digital(controller_digital_e_t b) {
    std::lock_guard<std::recursive_mutex> g(lock);
    return held[b];
}
bool pros::Controller::get_digital_new_press(controller_digital_e_t b) {
    std::lock_guard<std::recursive_mutex> g(lock);
    if (!held[b] || seen[b]) return false;
    return seen[b] = true;
}
void pros::Controller::print(int line, int, const char* fmt, ...) {
    char text[128];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);
    std::lock_guard<std::recursive_mutex> g(lock);
    if (line >= 0 && line < 3) controllerLines[line] = text;
}

void lemlib::Chassis::setPose(float x, float y, float theta, bool) { from = to = {x, y, theta}; moveMs = 0; }
lemlib::Pose lemlib::Chassis::getPose(bool, bool) {
    float t = moveMs ? std::min(1.0f, (pros::millis() - moveStart) / (float)moveMs) : 1.0f;
    float s = t * t * (3 - 2 * t);
    return {from.x + (to.x - from.x) * s, from.y + (to.y - from.y) * s, from.theta + (to.theta - from.theta) * s};
}
void lemlib::Chassis::turnToHeading(float theta, int, TurnToHeadingParams, bool async) {
    Pose p = getPose();
    startMove({p.x, p.y, theta + robot.turnError}, async);
}
void lemlib::Chassis::moveToPoint(float x, float y, int, MoveToPointParams, bool async) {
    startMove({x + robot.driveError / 4, y + robot.driveError, getPose().theta}, async);
}
void lemlib::Chassis::cancelMotion() { from = to = getPose(); moveMs = 0; }
void lemlib::Chassis::cancelAllMotions() {
    cancelMotion();
    // Only the push check calls this. In the browser, its pod works the first time and
    // skips the second time, and so on.
    if (live) { robot.podStuck = robot.pushed && !robot.podStuck; robot.pushed = true; }
}
bool lemlib::Chassis::isInMotion() { return moveMs && pros::millis() - moveStart < moveMs; }
void lemlib::Chassis::waitUntilDone() { while (isInMotion()) pros::delay(10); }

#ifndef __EMSCRIPTEN__
// ─── SHOTS: PLAY EACH TOOL AND PHOTOGRAPH EVERY SCREEN ──────────────────────
namespace {

// "When `when` is on the screen, do `action`." Actions: "tap:LABEL" touches the
// middle of that text, "A", "B", "X", "UP", "DOWN", "LEFT", "RIGHT" press a
// controller button. Each step runs once, or `times` times.
struct Step { std::string when, action; int times = 1; int waitMs = 600; };

struct Finished {};  // thrown to stop a tool that has shown everything

std::string outDir, scenarioName;
std::vector<Step> steps;
std::set<std::string> captured, allProblems;
int shotCount = 0, problemShots = 0;
uint64_t seenVersion = 0;
uint32_t stableSince = 0, actionUntil = 0, nextActionAt = 0, scenarioStart = 0;
int waitingStep = -1;
uint32_t waitingSince = 0;

const std::map<std::string, int> buttonIds = {
    {"A", DIGITAL_A}, {"B", DIGITAL_B}, {"X", DIGITAL_X}, {"UP", DIGITAL_UP},
    {"DOWN", DIGITAL_DOWN}, {"LEFT", DIGITAL_LEFT}, {"RIGHT", DIGITAL_RIGHT}};

// An exact match wins, then a button with its key ("READY (A)"), so "READY"
// finds the button and not "Then press READY".
const preview::Text* findText(const std::string& part) {
    for (const auto& t : preview::visibleText())
        if (t.text == part) return &t;
    for (const auto& t : preview::visibleText())
        if (t.text.rfind(part + " (", 0) == 0) return &t;
    for (const auto& t : preview::visibleText())
        if (t.text.find(part) != std::string::npos) return &t;
    return nullptr;
}

void capture() {
    if (preview::visibleText().empty() || !captured.insert(preview::layoutKey()).second) return;
    char name[160];
    snprintf(name, sizeof(name), "%s-%03d.png", scenarioName.c_str(), ++shotCount);
    if (!preview::savePng(outDir + "/" + name)) { fprintf(stderr, "cannot write %s/%s\n", outDir.c_str(), name); exit(2); }
    if (!preview::problems().empty()) problemShots++;
    for (const std::string& p : preview::problems())
        if (allProblems.insert(p).second) printf("  %s: %s\n", name, p.c_str());
}

void tick() {
    uint32_t now = clockMs;
    if (now - scenarioStart > 3 * 3600 * 1000u) {
        printf("  %s: stuck, the tool never finished\n", scenarioName.c_str());
        allProblems.insert(scenarioName + " stuck");
        throw Finished{};
    }
    if (preview::changedSince(seenVersion)) stableSince = now;
    if (now - stableSince == 300) capture();

    if (actionUntil) {
        if (now < actionUntil) return;
        touchAt(0, 0, false);
        for (auto& b : buttonIds) press(b.second, false);
        actionUntil = 0;
        nextActionAt = now + 500;
    }
    if (now < nextActionAt) return;
    for (size_t i = 0; i < steps.size(); i++) {
        Step& s = steps[i];
        if (s.times <= 0 || !findText(s.when)) continue;
        if (waitingStep != (int)i) { waitingStep = (int)i; waitingSince = now; }
        if (now - waitingSince < (uint32_t)s.waitMs) return;
        waitingStep = -1;
        s.times--;
        if (s.action == "stop") throw Finished{};
        if (s.action.rfind("tap:", 0) == 0) {
            const preview::Text* target = findText(s.action.substr(4));
            if (!target) { allProblems.insert("no " + s.action); printf("  %s: nothing on screen to %s\n", scenarioName.c_str(), s.action.c_str()); return; }
            touchAt((target->box.x0 + target->box.x1) / 2, (target->box.y0 + target->box.y1) / 2, true);
        } else {
            press(buttonIds.at(s.action), true);
        }
        actionUntil = now + 150;
        return;
    }
    waitingStep = -1;
}

void play(const char* name, Robot r, std::vector<Step> script, std::function<void()> tool) {
    scenarioName = name;
    robot = r;
    steps = std::move(script);
    captured.clear();
    shotCount = 0;
    lateral_controller = {5.5f, 0, 22};
    angular_controller = {4.5f, 0, 16};
    pros::screen::set_eraser(0);
    pros::screen::erase();
    touchAt(0, 0, false);
    for (auto& b : buttonIds) press(b.second, false);
    actionUntil = 0;
    nextActionAt = clockMs;
    scenarioStart = stableSince = clockMs;
    waitingStep = -1;
    chassis.setPose(0, 0, 0);
    onTick = tick;
    try { tool(); } catch (Finished&) {}
    onTick = nullptr;
    capture();
    printf("%s: %d screens, %u s of robot time\n", name, shotCount, (unsigned)((clockMs - scenarioStart) / 1000));
}

void playEverything() {
    Robot good, bad;
    bad.batteryMv = 11350; bad.batteryPct = 24; bad.motorTemp = 56;
    bad.turnError = 3.4f; bad.driveError = 2.3f; bad.imuOffset = 0.9;
    Robot warm = good;
    warm.batteryPct = 42; warm.motorTemp = 44;

    std::vector<Step> menu;
    for (const char* key : {"DOWN", "DOWN", "DOWN", "UP", "DOWN", "UP", "RIGHT", "UP", "UP", "UP", "LEFT"}) menu.push_back({"TUNING MENU", key});
    menu.push_back({"TUNING MENU", "tap:EXIT"});
    play("menu", good, menu, [] { tuningMenu(); drawDriveStatus(-12.34, 104.5, -123.45, 78.7); });

    for (auto& h : {std::pair<const char*, Robot>{"health-good", good}, {"health-warm", warm}, {"health-bad", bad}})
        play(h.first, h.second, {{"HEALTH", "B", 1, 2000}}, robotHealthCheck);

    Robot push = good, stuck = good, unplugged = good;
    unplugged.motorsUnplugged = true;
    push.pushed = stuck.pushed = stuck.podStuck = true;
    play("push-check-idle", good, {{"PUSH", "B", 1, 3000}}, [] { handPushCheck(); });
    play("push-check-pass", push, {{"PUSH", "X", 1, 9000}, {"PUSH", "tap:DONE", 1, 9000}}, [] { handPushCheck(); });
    play("push-check-fail", stuck, {{"PUSH", "tap:DONE", 1, 9000}}, [] { handPushCheck(); });
    play("push-check-motors", unplugged, {{"PUSH", "tap:DONE", 1, 9000}}, [] { handPushCheck(); });

    play("number-input", good, {{"SAVE", "tap:+0.1"}, {"SAVE", "tap:-0.1"}, {"SAVE", "UP"}, {"SAVE", "RIGHT", 3},
                                {"SAVE", "A"}, {"SAVE", "DOWN"}, {"SAVE", "tap:SAVE"}},
         [] { double v = 4.5; inputDecimal("Angular kP", 0.5, 10.0, v); });

    for (auto& r : {std::pair<const char*, Robot>{"good", good}, {"bad", bad}}) {
        std::string tag = r.first;
        play(("imu-" + tag).c_str(), r.second,
             {{"READY", "tap:READY", 99, 2500}, {"AGAIN", "tap:AGAIN", 2}, {"AGAIN", "LEFT"}, {"AGAIN", "tap:NEXT", 99}}, validateIMU);
        play(("angular-" + tag).c_str(), r.second,
             {{"READY", "tap:READY", 999, 2500}, {"START", "RIGHT"}, {"START", "DOWN"}, {"START", "LEFT"},
              {"START", "tap:START"},
              {"OF 10", "RIGHT", 2, 2000}, {"OF 10", "UP"}, {"OF 10", "DOWN"}, {"OF 10", "tap:OVERSHOOT"}, {"OF 10", "tap:UNDERSHOOT", 1, 2000},
              {"OF 10", "tap:OSCILLATES", 1, 2000}, {"OF 10", "tap:LOOKS GOOD", 99, 2000}}, guidedAngularPIDTuning);
        play(("lateral-" + tag).c_str(), r.second,
             {{"READY", "tap:READY", 999, 2500}, {"START", "RIGHT"}, {"START", "DOWN"}, {"START", "LEFT"},
              {"START", "tap:START"},
              {"OF 10", "RIGHT", 2, 2000}, {"OF 10", "UP"}, {"OF 10", "DOWN"}, {"OF 10", "tap:OVERSHOOT"}, {"OF 10", "tap:UNDERSHOOT", 1, 2000},
              {"OF 10", "tap:OSCILLATES", 1, 2000}, {"OF 10", "tap:LOOKS GOOD", 99, 2000}}, guidedLateralPIDTuning);
        play(("combined-" + tag).c_str(), r.second,
             {{"START", "RIGHT"}, {"START", "DOWN"}, {"START", "LEFT"}, {"START", "tap:START"},
              {"READY", "tap:READY", 99, 2500}}, combinedPIDValidation);
    }
    Robot drifting = bad;
    drifting.imuDrift = 0.4;
    play("imu-drift", drifting, {{"READY", "tap:READY", 99, 2500}, {"AGAIN", "tap:NEXT", 99}}, validateIMU);
    play("angular-exit", good, {{"READY", "tap:READY", 99, 2500}, {"START", "tap:START"},
                                {"OF 10", "tap:EXIT", 1, 2000}}, guidedAngularPIDTuning);
    Robot offTape = good;
    offTape.driveError = 4;
    play("lateral-off-tape", offTape, {{"READY", "tap:READY", 99, 2500}, {"START", "tap:START"},
                                       {"OF 10", "tap:EXIT", 1, 2000}}, guidedLateralPIDTuning);
    play("lateral-skip", good, {{"READY", "tap:READY", 2, 2500}, {"START", "tap:START"}, {"LATERAL 1", "X", 1, 100},
                                {"PUSH", "tap:DONE", 99, 2500}, {"READY", "tap:SKIP", 1, 2500},
                                {"READY", "tap:READY", 99, 2500}, {"OF 10", "tap:EXIT", 1, 2000}}, guidedLateralPIDTuning);
    // SKIP once while the robot moves, then once on the READY screen after the push check
    play("angular-skip", good, {{"READY", "tap:READY", 1, 2500}, {"START", "tap:START"}, {"ANGULAR 1", "X", 1, 100},
                                {"PUSH", "tap:DONE", 99, 2500}, {"READY", "tap:SKIP", 1, 2500},
                                {"READY", "tap:READY", 99, 2500}, {"OF 10", "tap:EXIT", 1, 2000}}, guidedAngularPIDTuning);
    play("combined-skip", good, {{"START", "tap:START"}, {"READY", "tap:READY", 1, 2500}, {"PATH 1/7", "X", 1, 600},
                                 {"PUSH", "tap:DONE", 99, 2500}, {"READY", "tap:SKIP", 1, 2500},
                                 {"READY", "tap:READY", 99, 2500}}, combinedPIDValidation);
    play("combined-skip-all", good, {{"START", "tap:START"}, {"PUSH", "tap:DONE", 99, 2500},
                                     {"SKIP", "tap:SKIP", 99, 2500}}, combinedPIDValidation);
    play("imu-skip", good, {{"PUSH", "tap:DONE", 99, 2500},
                            {"HOLD TIGHT", "X", 1, 1500}, {"ON THE TAPE", "tap:READY", 1, 2500},
                            {"IMU 4/5", "tap:SKIP", 1, 2500}, {"READY", "tap:READY", 99, 2500},
                            {"AGAIN", "tap:NEXT", 99}}, validateIMU);
    play("lateral-exit", good, {{"READY", "tap:READY", 99, 2500}, {"START", "tap:START"},
                                {"OF 10", "tap:EXIT", 1, 2000}}, guidedLateralPIDTuning);
}

int shots(const std::string& folder) {
    outDir = folder;
    std::filesystem::create_directories(outDir);
    preview::onErase([] { if (onTick) capture(); });
    preview::opaqueText = getenv("TRANSPARENT_TEXT") == nullptr;
    playEverything();
    if (allProblems.empty()) { printf("No layout problems found.\n"); return 0; }
    printf("%zu layout problems on %d screens.\n", allProblems.size(), problemShots);
    return 1;
}

// ─── LIVE: USE THE SCREENS IN A WEB BROWSER ─────────────────────────────────
std::string page() {
    std::ifstream file("page.html");
    if (!file) { fprintf(stderr, "run this from tools/brain-preview\n"); exit(2); }
    std::stringstream text;
    text << file.rdbuf();
    std::string html = text.str(), slot = "{{{ SCRIPT }}}";  // only "make web" fills this
    size_t at = html.find(slot);
    return at == std::string::npos ? html : html.erase(at, slot.size());
}

int number(const std::string& url, const std::string& name) {
    for (const char* sep : {"?", "&"}) {
        size_t p = url.find(sep + name + "=");
        if (p != std::string::npos) return atoi(url.c_str() + p + name.size() + 2);
    }
    return 0;
}

void serve(int port) {
    int server = socket(AF_INET, SOCK_STREAM, 0), yes = 1;
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // this computer only
    if (bind(server, (sockaddr*)&addr, sizeof(addr)) || listen(server, 16)) {
        perror("cannot open the port");
        exit(2);
    }
    const std::string home = page();
    printf("Open http://localhost:%d in a browser. Press Ctrl+C to stop.\n", port);
    fflush(stdout);
    while (true) {
        int c = accept(server, nullptr, nullptr);
        if (c < 0) continue;
        timeval timeout{1, 0};  // browsers open spare connections that never send anything
        setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
        char request[4096];
        ssize_t n = recv(c, request, sizeof(request) - 1, 0);
        if (n <= 0) { close(c); continue; }
        request[n] = 0;
        std::string url(request);
        size_t a = url.find(' ');
        url = a == std::string::npos ? "" : url.substr(a + 1, url.find(' ', a + 1) - a - 1);
        std::string type = "text/plain; charset=utf-8", body;
        {
            std::lock_guard<std::recursive_mutex> g(lock);
            if (url == "/") { type = "text/html"; body = home; }
            else if (url == "/screen") { type = "image/png"; auto p = preview::png(); body.assign(p.begin(), p.end()); }
            else if (url == "/lcd") body = controllerLines[0] + "\n" + controllerLines[1] + "\n" + controllerLines[2];
            else if (url.rfind("/touch", 0) == 0) touchAt(number(url, "x"), number(url, "y"), number(url, "down"));
            else if (url.rfind("/key", 0) == 0) press(number(url, "b"), number(url, "down"));
        }
        std::string reply = "HTTP/1.1 200 OK\r\nConnection: close\r\nCache-Control: no-store\r\nContent-Type: " + type +
                            "\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
        for (size_t sent = 0; sent < reply.size();) {
            ssize_t k = send(c, reply.data() + sent, reply.size() - sent, 0);
            if (k <= 0) break;
            sent += (size_t)k;
        }
        close(c);
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "shots") return shots(argc > 2 ? argv[2] : "shots");
    if (mode == "live") {
        signal(SIGPIPE, SIG_IGN);
        live = true;
        std::thread(serve, argc > 2 ? atoi(argv[2]) : 8080).detach();
        while (true) {
            tuningMenu();
            pros::delay(4000);
        }
    }
    fprintf(stderr, "usage: %s shots <folder> | live [port]\n", argv[0]);
    return 2;
}

#else
// ─── WEB: THE TUNER RUNS INSIDE THE PAGE ────────────────────────────────────
extern "C" {
EMSCRIPTEN_KEEPALIVE void brain_touch(int x, int y, int down) { touchAt(x, y, down); }
EMSCRIPTEN_KEEPALIVE void brain_key(int button, int down) { press(button, down); }
EMSCRIPTEN_KEEPALIVE const uint8_t* brain_pixels() {
    static std::vector<uint8_t> image;
    image = preview::rgba();
    return image.data();
}
EMSCRIPTEN_KEEPALIVE const char* brain_lcd() {
    static std::string text;
    text = controllerLines[0] + "\n" + controllerLines[1] + "\n" + controllerLines[2];
    return text.c_str();
}
}

int main() {
    live = true;
    while (true) {
        tuningMenu();
        pros::delay(4000);
    }
}
#endif
