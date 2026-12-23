#pragma once
/* Local control command IDs are independent of the network implementation. */
enum valve_commands {
    CMD_PILOT_OPEN = 0,
    CMD_NORMALLY_OPEN_OPEN = 1,
    CMD_DUMP_OPEN = 2,
    CMD_PILOT_CLOSE = 3,
    CMD_NORMALLY_OPEN_CLOSE = 4,
    CMD_DUMP_CLOSE = 5,
    CMD_SEQUENCE = 6,
    CMD_ABORT = 7,
    /* Operator acknowledgement of the board overpressure latch. Accepted
     * only below the relief pressure; never moves a valve. */
    CMD_OVERPRESSURE_ACK = 16,
    /* Capture the U6 total-current no-load zero (valve_sensors.h). The Data
     * Acquisition thread accepts it only in Startup or Idle, not aborted,
     * pilot off; it never moves a valve and reports by WARNING text. */
    CMD_CURRENT_ZERO = 17,
};
enum actuator_commands {
    CMD_NITROGEN_CLOSE = 12,
    CMD_NITROUS_CLOSE = 13,
    CMD_IGNITER_SEQUENCE = 14,
};
/* CMD_LINK_HOLD 18 and CMD_LINK_HOLD_CANCEL 19: planned link outage hold. */
#include "link_outage_hold.h"
