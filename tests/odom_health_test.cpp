// Runs on a computer, no robot needed:
//   g++ -std=c++17 -Iinclude tests/odom_health_test.cpp -o odom_health_test && ./odom_health_test

#include "pidtestsuite/odom_health.h"
#include <cstdio>
#include <cstring>

static int failures = 0;

#define CHECK(cond)                                                   \
    do {                                                              \
        if (!(cond)) {                                                \
            std::printf("FAIL %s:%d  %s\n", __func__, __LINE__, #cond); \
            failures++;                                               \
        }                                                             \
    } while (0)

// A robot being pushed: the pod follows the wheels times podScale.
struct Push {
    PodMonitor monitor;
    double wheel = 0, pod = 0;

    void roll(double inches, double podScale, double wheelScale = 1.0) {
        const int steps = 100;
        for (int i = 0; i < steps; i++) {
            wheel += inches / steps * wheelScale;
            pod += inches / steps * podScale;
            monitor.update(wheel, pod, true, true);
        }
    }
};

static void healthyPodPassesAfterBothDirections() {
    Push p;
    p.roll(20, 1.0);
    CHECK(p.monitor.status() == PodStatus::OK);
    CHECK(p.monitor.verdict() == PodVerdict::INCOMPLETE);
    p.roll(-20, 1.0);
    CHECK(p.monitor.verdict() == PodVerdict::PASS);
}

static void smallScaleErrorStillPasses() {
    Push p;
    p.roll(20, 0.93);
    p.roll(-20, 1.08);
    CHECK(p.monitor.verdict() == PodVerdict::PASS);
}

static void stillRobotIsNeverAFault() {
    Push p;
    for (int i = 0; i < 5000; i++) {
        double noise = (i % 2) ? 0.01 : -0.01;
        p.monitor.update(noise, -noise, true, true);
    }
    CHECK(p.monitor.status() == PodStatus::WAITING);
    CHECK(p.monitor.verdict() == PodVerdict::INCOMPLETE);
}

static void deadPodIsCaughtWithinThreeInches() {
    Push p;
    p.roll(3, 0.0);
    CHECK(p.monitor.status() == PodStatus::STOPPED);
    CHECK(p.monitor.verdict() == PodVerdict::FAIL);
}

static void podThatCutsOutFailsEvenIfItRecovers() {
    Push p;
    p.roll(20, 1.0);
    p.roll(5, 0.0);
    p.roll(20, 1.0);
    p.roll(-40, 1.0);
    CHECK(p.monitor.status() == PodStatus::OK);
    CHECK(p.monitor.firstFault() == PodStatus::STOPPED);
    CHECK(p.monitor.verdict() == PodVerdict::FAIL);
}

static void wrongDirectionAndWrongScale() {
    Push back, low, high, idle;
    back.roll(10, -1.0);
    CHECK(back.monitor.status() == PodStatus::BACKWARDS);
    low.roll(10, 0.6);
    CHECK(low.monitor.status() == PodStatus::READS_LOW);
    high.roll(10, 1.5);
    CHECK(high.monitor.status() == PodStatus::READS_HIGH);
    idle.roll(10, 1.0, 0.0);
    CHECK(idle.monitor.status() == PodStatus::WHEELS_NOT_TURNING);
}

static void gearSlopOnDirectionChangeIsForgiven() {
    Push p;
    for (int i = 0; i < 4; i++) {
        p.roll(10, 1.0);
        p.roll(-0.6, 1.0, 0.0); // pod moves first while the gears take up slack
        p.roll(-10, 1.0);
        p.roll(0.6, 1.0, 0.0);
    }
    CHECK(p.monitor.verdict() == PodVerdict::PASS);
}

static void unpluggedSensors() {
    PodMonitor one;
    one.update(0, 0, true, true);
    one.update(0, 0, true, false); // one bad read is ignored
    one.update(0, 0, true, true);
    CHECK(one.faultCount() == 0);

    PodMonitor pod, drive;
    for (int i = 0; i < 50; i++) {
        pod.update(0, 0, true, false);
        drive.update(0, 0, false, true);
    }
    CHECK(pod.status() == PodStatus::POD_UNPLUGGED);
    CHECK(pod.faultCount() == 1); // one unplug is one fault, not fifty
    CHECK(drive.status() == PodStatus::DRIVE_UNPLUGGED);

    // Plugged back in with the count restarted: no false reading from the jump.
    pod.update(500, 0, true, true);
    pod.update(502.5, 2.5, true, true);
    CHECK(pod.status() == PodStatus::OK);
    CHECK(pod.faultCount() == 1);
}

static void brainMessages() {
    auto says = [](const Push& p, const char* text) { return !std::strcmp(pushCheckMessage(p.monitor), text); };
    Push good;
    CHECK(says(good, "PUSH FORWARD"));
    good.roll(20, 1.0);
    CHECK(says(good, "PUSH BACK"));
    good.roll(-20, 1.0);
    CHECK(says(good, "POD INTACT"));
    good.roll(5, 0.0);
    CHECK(says(good, "POD SKIPPING"));
    good.roll(20, 1.0); // works again, but it did cut out
    CHECK(says(good, "POD SKIPPING"));

    const double podScales[] = {-1.0, 0.6, 1.5};
    for (double podScale : podScales) {
        Push bad;
        bad.roll(10, podScale);
        CHECK(says(bad, "POD SKIPPING"));
    }

    // Not the pod's fault
    Push idle, unplugged;
    idle.roll(10, 1.0, 0.0);
    CHECK(says(idle, "WHEELS STUCK"));
    for (int i = 0; i < 50; i++) unplugged.monitor.update(0, 0, false, true);
    CHECK(says(unplugged, "MOTOR UNPLUGGED"));
}

static void medianIgnoresBadMotors() {
    double out = 0;
    double slipping[] = {10, 0, 10.2};
    CHECK(medianReading(slipping, 3, out) && out == 10);
    double unplugged[] = {INFINITY, 4, 6};
    CHECK(medianReading(unplugged, 3, out) && out == 5);
    double none[] = {INFINITY, INFINITY};
    CHECK(!medianReading(none, 2, out));
}

static void textFitsTheController() {
    for (int i = 0; i <= (int)PodStatus::DRIVE_UNPLUGGED; i++) {
        PodStatus s = (PodStatus)i;
        CHECK(podStatusName(s)[0] != '\0');
        CHECK(std::strlen(podStatusName(s)) <= 15); // one controller line
    }
}

int main() {
    healthyPodPassesAfterBothDirections();
    smallScaleErrorStillPasses();
    stillRobotIsNeverAFault();
    deadPodIsCaughtWithinThreeInches();
    podThatCutsOutFailsEvenIfItRecovers();
    wrongDirectionAndWrongScale();
    gearSlopOnDirectionChangeIsForgiven();
    unpluggedSensors();
    medianIgnoresBadMotors();
    brainMessages();
    textFitsTheController();
    std::printf(failures ? "%d check(s) failed\n" : "All odom health checks passed\n", failures);
    return failures ? 1 : 0;
}
