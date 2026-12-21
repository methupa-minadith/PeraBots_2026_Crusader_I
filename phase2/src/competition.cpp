#include "competition.h"

#include <Arduino.h>
#include "wifi_serial.h"

#include "cal_nvs.h"
#include "hal_drive.h"
#include "hal_ui.h"
#include "pins.h"
#include "section_board.h"
#include "section_maze.h"
#include "section_obstacle.h"

namespace comp {

namespace {

Mode gMode = Mode::Full;

void dispatchStart() {
    if (anyActive()) {
        stopAll("START");
        return;
    }

    switch (gMode) {
        case Mode::Full:
            Console.printf("[COMP] Starting FULL autonomous run (S1 -> S2 -> S3)...\r\n");
            section1::requestStart();
            break;
        case Mode::S1:
            section1::requestStart();
            break;
        case Mode::S2:
            section2::requestStartStandalone();
            break;
        case Mode::S3:
            section3::requestStartStandalone(false);
            break;
    }
}

}  // namespace

void begin() {
    gMode = Mode::Full;
    // Drain any stale boot button edges
    (void)hal::ui::takePressEdge(MCP_BIT_START);
    (void)hal::ui::takePressEdge(MCP_BIT_CAL);
    (void)hal::ui::takePressEdge(MCP_BIT_MODE);
    showIdleRgb();
    Console.printf("[COMP] Mode=%s (%s RGB) | MODE btn cycles FULL/S1/S2/S3 | CAL btn saves gyro+white\r\n",
                  modeName(gMode), modeColorName(gMode));
}

Mode mode() {
    return gMode;
}

const char* modeName(Mode m) {
    switch (m) {
        case Mode::Full: return "FULL";
        case Mode::S1:   return "S1";
        case Mode::S2:   return "S2";
        case Mode::S3:   return "S3";
        default:         return "?";
    }
}

const char* modeColorName(Mode m) {
    switch (m) {
        case Mode::Full: return "Cyan";
        case Mode::S1:   return "Blue";
        case Mode::S2:   return "Purple";
        case Mode::S3:   return "Orange";
        default:         return "?";
    }
}

void showIdleRgb() {
    switch (gMode) {
        case Mode::Full: hal::ui::setRgb(0,  40, 40); break;  // Cyan
        case Mode::S1:   hal::ui::setRgb(0,   0, 50); break;  // Blue
        case Mode::S2:   hal::ui::setRgb(40,  0, 50); break;  // Purple
        case Mode::S3:   hal::ui::setRgb(50, 25,  0); break;  // Orange
    }
}

void setMode(Mode m) {
    gMode = m;
    if (!anyActive()) {
        showIdleRgb();
    }
    Console.printf("[MODE] -> %s (%s RGB)\r\n", modeName(gMode), modeColorName(gMode));
}

void nextMode() {
    uint8_t next = static_cast<uint8_t>((static_cast<uint8_t>(gMode) + 1U) % 4U);
    setMode(static_cast<Mode>(next));
}

bool anyActive() {
    return section1::active() || section2::active() || section3::active();
}

void stopAll(const char* why) {
    bool stopped = false;
    if (section1::active()) {
        section1::requestStop(why);
        stopped = true;
    }
    if (section2::active()) {
        section2::requestStop(why);
        stopped = true;
    }
    if (section3::active()) {
        section3::requestStop(why);
        stopped = true;
    }
    if (!stopped) {
        hal::drive::stop();
        hal::ui::setRgb(50, 0, 0);
        Console.printf("[COMP] idle (motors off)\r\n");
    }
}

void tick() {
    // 1. Physical START button always works (start active mode OR instant E-stop)
    if (hal::ui::takePressEdge(MCP_BIT_START)) {
        dispatchStart();
        return;  // Return immediately so CALIB state gets a fresh millis() on next loop
    }

    // 2. MODE and CAL buttons only act while idle
    if (!anyActive()) {
        if (hal::ui::takePressEdge(MCP_BIT_MODE)) {
            nextMode();
        }
        if (hal::ui::takePressEdge(MCP_BIT_CAL)) {
            cal::runQuickCal();
            showIdleRgb();
        }
    }

    // 3. Advance active section state machines
    section1::update();
    section2::update();
    section3::update();

    // 4. Autonomous FULL-mode handoff: S1 -> S2 -> S3
    if (section1::completed()) {
        section1::clearCompleted();
        if (gMode == Mode::Full) {
            Console.printf("[COMP] FULL mode handoff: S1 -> S2 Maze!\r\n");
            section2::startFromTransition();
        }
    }

    if (section2::completed()) {
        section2::clearCompleted();
        if (gMode == Mode::Full) {
            Console.printf("[COMP] FULL mode handoff: S2 -> S3 Nine-Point Board!\r\n");
            section3::startFromMaze();
        }
    }

    if (section3::completed()) {
        section3::clearCompleted();
        if (gMode == Mode::Full) {
            Console.printf("[COMP] FULL AUTONOMOUS QUEST COMPLETE (S1 -> S2 -> S3 -> END)!\r\n");
        }
    }
}

}  // namespace comp
