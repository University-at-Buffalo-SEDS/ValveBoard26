#ifndef LAUNCH_NETWORK_H
#define LAUNCH_NETWORK_H
#include "sedsnet.h"

/* LAUNCH_EXCHANGE packets between the network and launch_link.c. */
/* From the packet handler: keeps the message for the next service pass. */
void launch_network_handle(const SedsPacketView *packet);
/* Every pass of the telemetry thread, outside the router lock. */
void launch_network_service(void);
#endif
