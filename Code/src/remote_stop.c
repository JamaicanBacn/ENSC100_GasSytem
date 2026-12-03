#include "remote_stop.h"

bool remote_stop_accept(remote_stop_t *remote, stop_message_t message, uint64_t now)
{
    if (message.kind != STOP_STATUS && message.kind != STOP_UPDATE) return false;

    if (stop_newer_snapshot(message, remote->snapshot)) {
        remote->snapshot = message;
        remote->button_pending = false;
        // Warm-up and lost messages cannot clear an existing stop.
        if (message.phase != STOP_WARMING) remote->latched = message.phase != STOP_READY;
    } else if (!stop_same_snapshot(message, remote->snapshot)) {
        return false;
    }

    remote->last_status = now;
    return true;
}

bool remote_stop_live(const remote_stop_t *remote, uint64_t now)
{
    return remote->snapshot.session && now - remote->last_status < STOP_LINK_TIMEOUT_MS;
}

bool remote_stop_press(remote_stop_t *remote, uint64_t now)
{
    if (!remote_stop_live(remote, now) || !stop_phase_has_button_action(remote->snapshot.phase)) {
        return false;
    }

    remote->button_pending = true;
    remote->button_attempts = 0;
    return true;
}

bool remote_stop_next_button(remote_stop_t *remote, uint64_t now, stop_message_t *message)
{
    if (!remote_stop_live(remote, now)) remote->button_pending = false;
    if (!remote->button_pending ||
        (remote->button_attempts && now - remote->last_button_send < STOP_RETRY_MS)) {
        return false;
    }

    *message = remote->snapshot;
    message->kind = STOP_BUTTON;

    remote->last_button_send = now;
    if (++remote->button_attempts == STOP_MAX_ATTEMPTS) remote->button_pending = false;
    return true;
}
