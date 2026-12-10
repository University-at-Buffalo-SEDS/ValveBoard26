/* The Actuator Board's Launch rule, as its admit_timed_launch: no age yet is "try again",
 * older than 5 s or more than 1 s ahead is refused, the igniter comes on 5 s after the stamp. */
#include "station_link.h"
static uint64_t now, due, igniter_at;
int actuator_deliver(const LinkPacket *p)
{
    uint8_t kind = 3; int64_t age = 0;
    if (due) return 0;
    if (link_actuator_stamp_age(p->time_epoch, p->timestamp, &kind, &age) || kind) return 1;
    if (age <= 5000 && age >= -1000) due = now + (uint64_t)(5000 - age);
    return 0;
}
void actuator_run(uint64_t ms) { now = ms; if (due && !igniter_at && now >= due) igniter_at = now; }
uint64_t actuator_igniter_at(void) { return igniter_at; }
