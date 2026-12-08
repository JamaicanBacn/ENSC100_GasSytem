#include <assert.h>
#include <stdio.h>
#include "detector_link.h"
#include "gas_alarm.h"
#include "remote_stop.h"
#include "stop_protocol.h"

static void update(detector_link_t *link, const gas_alarm_t *alarm)
{
    detector_link_update(link, gas_alarm_phase(alarm), alarm->event);
}

static void exchange(detector_link_t *link, remote_stop_t *remote, uint32_t now)
{
    stop_message_t outgoing;
    assert(detector_link_next(link, now, &outgoing));
    assert(remote_stop_accept(remote, outgoing, now));
    outgoing.kind = STOP_RECEIPT;
    assert(!detector_link_receive(link, outgoing, now));
    assert(link->attempts == STOP_MAX_ATTEMPTS && detector_link_live(link, now));
}

static void test_packets_and_retries(void)
{
    stop_message_t expected = {.kind = STOP_UPDATE, .phase = STOP_GAS,
                               .session = 5, .revision = 6, .event = 7};
    uint8_t bytes[STOP_PACKET_SIZE];
    stop_encode(expected, bytes);
    stop_message_t decoded;
    assert(stop_decode(bytes, sizeof(bytes), &decoded));
    assert(decoded.kind == expected.kind && stop_same_snapshot(decoded, expected));
    assert(!stop_decode(bytes, sizeof(bytes) - 1, &decoded));
    bytes[4] = 255;
    assert(!stop_decode(bytes, sizeof(bytes), &decoded));

    detector_link_t link = {.snapshot.session = 1};
    assert(detector_link_update(&link, STOP_TEST, 1));
    for (unsigned i = 0; i < STOP_MAX_ATTEMPTS; ++i) {
        uint32_t t = i * STOP_RETRY_MS;
        assert(detector_link_next(&link, t, &decoded) && decoded.kind == STOP_UPDATE);
        assert(!detector_link_next(&link, t + STOP_RETRY_MS - 1, &decoded));
    }
    uint32_t heartbeat = (STOP_MAX_ATTEMPTS - 1) * STOP_RETRY_MS + STOP_HEARTBEAT_MS;
    assert(detector_link_next(&link, heartbeat, &decoded) && decoded.kind == STOP_STATUS);
    assert(!detector_link_live(&link, heartbeat));
    stop_message_t receipt = decoded;
    receipt.kind = STOP_RECEIPT;
    assert(!detector_link_receive(&link, receipt, heartbeat));
    assert(detector_link_live(&link, heartbeat));
    assert(!detector_link_live(&link, heartbeat + STOP_LINK_TIMEOUT_MS));

    remote_stop_t remote = {0};
    assert(remote_stop_accept(&remote, decoded, heartbeat));
    assert(remote_stop_press(&remote, heartbeat));
    for (unsigned i = 0; i < STOP_MAX_ATTEMPTS; ++i) {
        uint32_t t = heartbeat + i * STOP_RETRY_MS;
        assert(remote_stop_next_button(&remote, t, &decoded) && decoded.kind == STOP_BUTTON);
        assert(!remote_stop_next_button(&remote, t + STOP_RETRY_MS - 1, &decoded));
    }
    assert(!remote_stop_next_button(&remote, heartbeat + 5 * STOP_RETRY_MS, &decoded));

    // An older snapshot cannot clear an alarm or renew the watchdog.
    stop_message_t stale = {.kind = STOP_STATUS, .phase = STOP_READY,
                            .session = 1, .revision = UINT32_MAX, .event = 0};
    assert(!remote_stop_accept(&remote, stale, heartbeat + 1000));
    assert(!remote_stop_live(&remote, heartbeat + STOP_LINK_TIMEOUT_MS));
    assert(remote.latched);
    assert(!remote_stop_press(&remote, heartbeat + STOP_LINK_TIMEOUT_MS));
}

static void test_buttons_and_alarm(void)
{
    detector_link_t link = {.snapshot.session = 1};
    remote_stop_t remote = {0};
    gas_alarm_t gas;
    gas_alarm_init(&gas, 0);

    assert(!remote.latched);
    assert(!remote_stop_live(&remote, 0));
    gas_alarm_sample(&gas, GAS_WARMUP_MS - 1, 1100, 500);
    assert(gas_alarm_phase(&gas) == STOP_WARMING);
    update(&link, &gas);
    exchange(&link, &remote, GAS_WARMUP_MS - 1);
    assert(!remote.latched);

    uint32_t t = GAS_WARMUP_MS;
    gas_alarm_sample(&gas, t, 750, 200);
    update(&link, &gas);
    exchange(&link, &remote, t);
    assert(!remote.latched);
    assert(!remote_stop_live(&remote, t + STOP_LINK_TIMEOUT_MS));
    assert(!remote.latched);
    assert(!remote_stop_live(&remote, t + (UINT64_C(1) << 32)));

    // Gas-board button starts the test and the servo knob clears it once.
    gas_alarm_press(&gas, true, t);
    update(&link, &gas);
    exchange(&link, &remote, ++t);
    assert(remote.latched);
    assert(remote_stop_press(&remote, t));
    stop_message_t button;
    assert(remote_stop_next_button(&remote, t, &button));
    assert(detector_link_receive(&link, button, t));
    gas_alarm_press(&gas, false, t);
    update(&link, &gas);
    assert(!detector_link_receive(&link, button, t));
    exchange(&link, &remote, ++t);
    assert(!remote.latched);
    assert(!remote_stop_next_button(&remote, t + STOP_RETRY_MS, &button));

    // The gas-board button can clear its own test too.
    gas_alarm_press(&gas, true, t);
    update(&link, &gas);
    exchange(&link, &remote, ++t);
    assert(remote_stop_press(&remote, t));
    assert(remote_stop_next_button(&remote, t, &button));
    gas_alarm_press(&gas, true, t);
    update(&link, &gas);
    assert(!detector_link_receive(&link, button, t));
    exchange(&link, &remote, ++t);
    assert(!remote.latched);

    // A real alarm supersedes an active test. A delayed test clear is stale.
    gas_alarm_press(&gas, true, t);
    update(&link, &gas);
    exchange(&link, &remote, ++t);
    assert(remote_stop_press(&remote, t));
    assert(remote_stop_next_button(&remote, t, &button));
    gas_alarm_sample(&gas, ++t, 750, 1200); // MQ-5 alone can trip.
    update(&link, &gas);
    assert(!detector_link_receive(&link, button, t));
    exchange(&link, &remote, t);
    assert(gas_alarm_phase(&gas) == STOP_GAS);
    assert(remote.latched);

    assert(remote_stop_press(&remote, t));
    assert(remote_stop_next_button(&remote, t, &button));
    assert(detector_link_receive(&link, button, t));
    gas_alarm_press(&gas, false, t);
    update(&link, &gas);
    assert(!detector_link_receive(&link, button, t));
    exchange(&link, &remote, ++t);
    assert(gas_alarm_phase(&gas) == STOP_ACKNOWLEDGED);
    gas_alarm_press(&gas, true, t);
    assert(gas_alarm_phase(&gas) == STOP_ACKNOWLEDGED);
    assert(remote.latched);

    // The detector must observe sustained low readings before reset.
    gas_alarm_sample(&gas, ++t, 750, 200);
    t += GAS_CLEAR_MS;
    gas_alarm_sample(&gas, t, 750, 200);
    assert(gas_alarm_phase(&gas) == STOP_ACKNOWLEDGED); // Gap interrupted the clear window.
    for (unsigned i = 0; i < 5; ++i) {
        t += 1000;
        gas_alarm_sample(&gas, t, 750, 200);
    }
    update(&link, &gas);
    exchange(&link, &remote, t);
    assert(gas_alarm_phase(&gas) == STOP_RESET_READY);
    assert(remote.latched);
    gas_alarm_t stale_gas = gas;
    gas_alarm_press(&stale_gas, true, t + GAS_SAMPLE_GAP_MS + 1);
    assert(gas_alarm_phase(&stale_gas) == STOP_ACKNOWLEDGED);
    gas_alarm_press(&gas, true, t);
    update(&link, &gas);
    exchange(&link, &remote, ++t);
    assert(!remote.latched);

    // A fresh detector boot sends warm-up, then samples again before reporting ready.
    gas_alarm_sample(&gas, ++t, 1200, 500);
    update(&link, &gas);
    exchange(&link, &remote, t);
    assert(remote.latched);
    gas_alarm_init(&gas, ++t);
    link = (detector_link_t){.snapshot.session = 2};
    assert(gas_alarm_phase(&gas) == STOP_WARMING);
    update(&link, &gas);
    exchange(&link, &remote, t);
    assert(remote.latched);
    t += GAS_WARMUP_MS;
    gas_alarm_sample(&gas, t, 750, 200);
    update(&link, &gas);
    exchange(&link, &remote, t);
    assert(!remote.latched);
}

int main(void)
{
    test_packets_and_retries();
    test_buttons_and_alarm();
    puts("Network stop protocol, warm-up, test buttons, gas latch, reboot and retry checks passed.");
    return 0;
}
