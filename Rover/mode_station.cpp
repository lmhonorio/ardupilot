#include "Rover.h"

// Only the companion may answer a live session. Never use SET_MODE as a
// completion signal: an operator changing the mode always cancels the job.
bool ModeStation::_enter()
{
    if (number == Number::CHARGE) {
        const int32_t seconds = g2.station_seconds;
        const float volts = g2.station_volts;
        if ((seconds > 0) == is_positive(volts) || seconds < 0 || is_negative(volts)) {
            return false;
        }
        return rover.station.begin(seconds ? StationSession::TIME : StationSession::VOLTS,
                                   seconds ? float(seconds) : volts, false);
    }
    return rover.station.begin(number == Number::DOCK ? StationSession::DOCK : StationSession::UNDOCK, -1, false);
}

void ModeStation::_exit()
{
    rover.station.cancel();
}

void ModeStation::update()
{
    rover.station.update();
}

bool StationSession::begin(uint8_t op, float value, bool in_mission)
{
    if (active() || rover.g2.station_enable != 1 || !rover.arming.is_armed() ||
        !isfinite(value) || op < DOCK || op > VOLTS) {
        return false;
    }
    const bool drive = op == DOCK || op == UNDOCK;
    if ((drive && (value < -1 || value > 2048 || !is_equal(value, roundf(value)))) ||
        (op == TIME && (value < 1 || value > 86400 || !is_equal(value, roundf(value)))) ||
        (op == VOLTS && (value < 1 || value > 100)) ||
        (drive && !rover.mode_guided.enter())) {
        return false;
    }
    *this = StationSession{};
    started = AP_HAL::millis();
    token = (uint32_t(get_random16()) << 16) ^ AP_HAL::micros();
    if (!token) {
        token = 1;
    }
    action = op;
    arg = value;
    mission = in_mission;
    motion = drive;
    rover.mode_hold.update();
    if (motion) {
        rover.gcs().send_text(MAV_SEVERITY_INFO, "%s ID %d", action == DOCK ? "DOCK" : "UNDOCK", int(arg));
    } else {
        rover.gcs().send_text(MAV_SEVERITY_INFO, "CHARGE %.2f %s: checking dock", double(arg), action == TIME ? "s" : "V");
    }
    return true;
}

void StationSession::receive(const mavlink_named_value_int_t &msg)
{
    if (!active() || msg.time_boot_ms != token || done || failed) {
        return;
    }
    const uint32_t now = AP_HAL::millis();
    if (strncmp(msg.name, "ST_FAIL", sizeof(msg.name)) == 0) {
        failed = true;
        return;
    }
    if (strncmp(msg.name, "ST_WAIT", sizeof(msg.name)) == 0 && !accepted) {
        alive = now;
        return;
    }
    if (!motion) {
        if (strncmp(msg.name, "ST_AT", sizeof(msg.name)) == 0) {
            accepted = true;
            alive = now;
        }
        return;
    }
    if (strncmp(msg.name, "ST_DONE", sizeof(msg.name)) == 0 && held) {
        done = true;
        rover.gcs().send_text(MAV_SEVERITY_INFO, "%s complete", action == DOCK ? "DOCK" : "UNDOCK");
        return;
    }
    if (strncmp(msg.name, "ST_KEEP", sizeof(msg.name)) == 0 && held) {
        alive = now;
        return;
    }
    // 11-bit sequence, signed 10-bit mm/s and signed 11-bit mrad/s (ROS yaw).
    const uint32_t bits = uint32_t(msg.value);
    const uint16_t seq = bits >> 21;
    const uint16_t delta = (seq - sequence) & 2047U;
    if (accepted && (delta == 0 || delta >= 1024)) {
        return;
    }
    if (strncmp(msg.name, "ST_STOP", sizeof(msg.name)) == 0) {
        held = true;
    } else if (strncmp(msg.name, "ST_GO", sizeof(msg.name)) == 0 && held) {
        held = false;
        move_ms = 0;
    } else if (strncmp(msg.name, "ST_MOVE", sizeof(msg.name)) == 0 && !held) {
        const int speed = int((bits >> 11) & 1023U) - 512;
        const int yaw = int(bits & 2047U) - 1024;
        if (abs(speed) > 125 || abs(yaw) > 460 || (action == UNDOCK && speed > 0)) {
            failed = true;
            return;
        }
        rover.mode_guided.set_desired_turn_rate_and_speed(-degrees(yaw * 0.001f) * 100.0f, speed * 0.001f);
        move_ms = now;
    } else {
        return;
    }
    sequence = seq;
    accepted = true;
    alive = now;
}

void StationSession::update()
{
    const uint32_t now = AP_HAL::millis();
    if (!active() || rover.g2.station_enable != 1 || !rover.arming.is_armed() ||
        (!accepted && now-started > 30000) || (alive && now-alive > 1800) ||
        (motion && now-started > 600000) || (move_ms && !held && now-move_ms > 600)) {
        failed = true;
    }
    if (failed) {
        rover.mode_hold.update();
        cancel();
        rover.gcs().send_text(MAV_SEVERITY_ERROR, "Station aborted: HOLD");
        rover.set_mode(rover.mode_hold, ModeReason::MISSION_END);
        return;
    }
    if (moving() && move_ms) {
        rover.mode_guided.update();
    } else {
        rover.mode_hold.update();
    }
    if (!motion && accepted) {
        if (!progress_ms || now-progress_ms >= 10000) {
            progress_ms = now;
            if (action == TIME) {
                const uint32_t elapsed = stable_ms ? (now-stable_ms)/1000U : 0;
                rover.gcs().send_text(MAV_SEVERITY_INFO, "CHARGE %lu/%lu s", (unsigned long)elapsed, (unsigned long)arg);
            } else if (rover.battery.healthy(0)) {
                rover.gcs().send_text(MAV_SEVERITY_INFO, "CHARGE %.2f/%.2f V", double(rover.battery.voltage(0)), double(arg));
            } else {
                rover.gcs().send_text(MAV_SEVERITY_WARNING, "CHARGE: battery 1 unavailable");
            }
        }
        if (now-alive > 800) {
            stable_ms = 0;
        } else if (action == VOLTS && (!rover.battery.healthy(0) || !isfinite(rover.battery.voltage(0)) ||
                                rover.battery.voltage(0) < arg)) {
            stable_ms = 0;
        } else if (!stable_ms) {
            stable_ms = now;
        } else if (now-stable_ms >= (action == TIME ? uint32_t(arg)*1000U : 5000U)) {
            done = true;
            rover.gcs().send_text(MAV_SEVERITY_INFO, "CHARGE: criterion reached");
        }
    }
    if (done) {
        if (!mission) {
            rover.set_mode(rover.mode_hold, ModeReason::MISSION_END);
        }
        return;
    }
    if (now-report >= 200) {
        report = now;
        mavlink_named_value_int_t out{};
        out.time_boot_ms = token;
        out.value = int32_t(roundf(action == VOLTS ? arg * 1000.0f : arg));
        const char *name = held ? "ST_HELD" : action == DOCK ? "ST_DOCK" :
                           action == UNDOCK ? "ST_EXIT" : action == TIME ? "ST_TIME" : "ST_VOLTS";
        strncpy(out.name, name, sizeof(out.name)-1);
        rover.gcs().send_to_active_channels(MAVLINK_MSG_ID_NAMED_VALUE_INT, (const char *)&out);
    }
}
