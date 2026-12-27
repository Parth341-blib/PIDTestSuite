#pragma once

// Decides whether the vertical odom pod is healthy while a person pushes the
// robot by hand. The drive wheels are the reference: if they roll and the pod
// does not, something is wrong with the build.
//
// This file does not use PROS or LemLib, so tests/odom_health_test.cpp can run
// it on a computer. push_check.h connects it to the real robot.

#include <cmath>

enum class PodStatus {
    WAITING,            // not pushed far enough to judge yet
    OK,                 // pod and drive wheels agree
    STOPPED,            // wheels roll, pod does not
    BACKWARDS,          // pod counts the opposite way
    READS_LOW,          // pod counts clearly less than the wheels
    READS_HIGH,         // pod counts clearly more than the wheels
    WHEELS_NOT_TURNING, // pod rolls, drive wheels do not
    POD_UNPLUGGED,      // no reading from the rotation sensor
    DRIVE_UNPLUGGED     // no reading from one side of the drive
};

enum class PodVerdict { INCOMPLETE, PASS, FAIL };

class PodMonitor {
public:
    // Travel (inches) compared at a time, and good travel needed each way to pass.
    static constexpr double SEGMENT_IN = 2.0;
    static constexpr double PASS_TRAVEL_IN = 12.0;

    // Call every loop with total inches travelled since any fixed point.
    // wheelIn is how far the pod should have rolled according to the drive wheels.
    void update(double wheelIn, double podIn, bool driveConnected, bool podConnected) {
        if (!podConnected || !driveConnected) {
            // A single bad read is normal on the V5, so wait for a few in a row.
            if (++badReads >= MAX_BAD_READS) {
                setFault(!podConnected ? PodStatus::POD_UNPLUGGED : PodStatus::DRIVE_UNPLUGGED,
                         badReads == MAX_BAD_READS);
                // The count may restart from zero once it is plugged back in.
                haveStart = false;
            }
            return;
        }
        badReads = 0;

        if (!haveStart) {
            startWheel = wheelIn;
            startPod = podIn;
            haveStart = true;
            return;
        }

        double wheel = wheelIn - startWheel;
        double pod = podIn - startPod;
        double wheelAbs = std::fabs(wheel);
        double podAbs = std::fabs(pod);
        if (std::fmax(wheelAbs, podAbs) < SEGMENT_IN) return;

        startWheel = wheelIn;
        startPod = podIn;

        PodStatus seen = classify(wheel, pod);
        if (seen == PodStatus::OK) {
            suspect = PodStatus::OK;
            current = PodStatus::OK;
            if (wheel > 0) goodForward += wheelAbs;
            else goodBackward += wheelAbs;
            return;
        }

        // A dead pod is reported at once. Gear slop when the push changes
        // direction can spoil one segment, so other faults need two in a row.
        bool confirmed = seen == PodStatus::STOPPED || seen == suspect;
        suspect = seen;
        if (confirmed) setFault(seen, true);
    }

    PodStatus status() const { return current; }
    PodStatus firstFault() const { return fault; } // OK if there was none
    int faultCount() const { return faults; }
    double forwardTravel() const { return goodForward; }
    double backwardTravel() const { return goodBackward; }

    PodVerdict verdict() const {
        // A fault stays on record even if the pod recovers: a pod that cuts out
        // now and then ruins tuning just like a dead one.
        if (faults > 0) return PodVerdict::FAIL;
        if (goodForward >= PASS_TRAVEL_IN && goodBackward >= PASS_TRAVEL_IN) return PodVerdict::PASS;
        return PodVerdict::INCOMPLETE;
    }

private:
    static constexpr int MAX_BAD_READS = 5;

    static PodStatus classify(double wheel, double pod) {
        double wheelAbs = std::fabs(wheel);
        double podAbs = std::fabs(pod);
        if (podAbs < 0.2 * wheelAbs) return PodStatus::STOPPED;
        if (wheelAbs < 0.2 * podAbs) return PodStatus::WHEELS_NOT_TURNING;
        if ((wheel > 0) != (pod > 0)) return PodStatus::BACKWARDS;
        if (podAbs < 0.8 * wheelAbs) return PodStatus::READS_LOW;
        if (podAbs > 1.25 * wheelAbs) return PodStatus::READS_HIGH;
        return PodStatus::OK;
    }

    void setFault(PodStatus s, bool countIt) {
        current = s;
        if (countIt) faults++;
        if (fault == PodStatus::OK) fault = s;
    }

    bool haveStart = false;
    double startWheel = 0, startPod = 0;
    double goodForward = 0, goodBackward = 0;
    int badReads = 0;
    int faults = 0;
    PodStatus current = PodStatus::WAITING;
    PodStatus suspect = PodStatus::OK;
    PodStatus fault = PodStatus::OK;
};

// Middle value of the motors on one side, so one unplugged or slipping motor
// does not spoil the reference. Skips readings that are not finite (PROS_ERR_F).
// Returns false if no motor gave a reading. Sorts the array it is given.
inline bool medianReading(double* values, int count, double& out) {
    int n = 0;
    for (int i = 0; i < count; i++) {
        if (std::isfinite(values[i])) values[n++] = values[i];
    }
    if (n == 0) return false;
    for (int i = 1; i < n; i++) {
        for (int j = i; j > 0 && values[j] < values[j - 1]; j--) {
            double tmp = values[j];
            values[j] = values[j - 1];
            values[j - 1] = tmp;
        }
    }
    out = (n % 2) ? values[n / 2] : (values[n / 2 - 1] + values[n / 2]) / 2.0;
    return true;
}

inline const char* podStatusName(PodStatus s) {
    switch (s) {
        case PodStatus::WAITING:            return "PUSH THE ROBOT";
        case PodStatus::OK:                 return "POD OK";
        case PodStatus::STOPPED:            return "POD NOT MOVING";
        case PodStatus::BACKWARDS:          return "POD COUNTS BACKWARDS";
        case PodStatus::READS_LOW:          return "POD READS TOO LOW";
        case PodStatus::READS_HIGH:         return "POD READS TOO HIGH";
        case PodStatus::WHEELS_NOT_TURNING: return "DRIVE WHEELS NOT TURNING";
        case PodStatus::POD_UNPLUGGED:      return "POD SENSOR UNPLUGGED";
        case PodStatus::DRIVE_UNPLUGGED:    return "DRIVE MOTORS UNPLUGGED";
    }
    return "";
}

// One line on what to look at. Kept under 60 characters to fit the screen.
inline const char* podStatusHint(PodStatus s) {
    switch (s) {
        case PodStatus::WAITING:            return "Roll it forward 1-2 ft, then back 1-2 ft.";
        case PodStatus::OK:                 return "Pod and drive wheels agree. Keep going.";
        case PodStatus::STOPPED:            return "Is the pod on the floor? Check wheel, shaft and screws.";
        case PodStatus::BACKWARDS:          return "Flip the sign of the rotation port in drive.cpp.";
        case PodStatus::READS_LOW:          return "Pod slips, or wheel size/drive rpm in code is wrong.";
        case PodStatus::READS_HIGH:         return "Drive slips, or wheel size/drive rpm in code is wrong.";
        case PodStatus::WHEELS_NOT_TURNING: return "Keep all wheels on the floor. Check the drive gears.";
        case PodStatus::POD_UNPLUGGED:      return "Check the rotation sensor cable and port number.";
        case PodStatus::DRIVE_UNPLUGGED:    return "Check the drive motor cables and port numbers.";
    }
    return "";
}
