#include "detector_link.h"

bool detector_link_update(detector_link_t *link, stop_phase_t phase, uint32_t event)
{
    if (link->snapshot.revision && link->snapshot.phase == phase &&
        link->snapshot.event == event) {
        return false;
    }

    link->snapshot.phase = phase;
    link->snapshot.event = event;
    if (++link->snapshot.revision == 0) link->snapshot.revision = 1;
    link->attempts = 0;
    link->applied_revision = 0;
    return true;
}

bool detector_link_receive(detector_link_t *link, stop_message_t incoming, uint32_t now)
{
    if (!stop_same_snapshot(incoming, link->snapshot)) return false;

    if (incoming.kind == STOP_RECEIPT) {
        link->attempts = STOP_MAX_ATTEMPTS;
        link->last_receipt = now;
        link->has_receipt = true;
        link->applied_revision = incoming.revision;
    }
    return incoming.kind == STOP_BUTTON && stop_phase_has_button_action(incoming.phase);
}

bool detector_link_live(const detector_link_t *link, uint32_t now)
{
    return link->has_receipt && now - link->last_receipt < STOP_LINK_TIMEOUT_MS;
}

bool detector_link_next(detector_link_t *link, uint32_t now, stop_message_t *message)
{
    // A detector with an unreadable session counter cannot publish a clear.
    if (!link->snapshot.session) return false;
    bool retrying = link->attempts < STOP_MAX_ATTEMPTS;
    uint32_t interval = retrying ? STOP_RETRY_MS : STOP_HEARTBEAT_MS;
    if (link->attempts && now - link->last_send < interval) return false;

    *message = link->snapshot;
    message->kind = retrying ? STOP_UPDATE : STOP_STATUS;
    if (retrying) ++link->attempts;
    link->last_send = now;
    return true;
}
