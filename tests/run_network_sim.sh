#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build_dir=$(mktemp -d)
trap 'rm -rf -- "$build_dir"' EXIT
mkdir -p "$build_dir/include/"{driver,esp_adc,freertos}
for header in driver/gpio.h esp_adc/adc_oneshot.h esp_err.h esp_event.h esp_idf_version.h \
    esp_log.h esp_mac.h esp_netif.h esp_now.h esp_timer.h esp_wifi.h \
    freertos/FreeRTOS.h freertos/queue.h freertos/task.h nvs.h nvs_flash.h; do
    printf '#include "idf_shim.h"\n' > "$build_dir/include/$header"
done

# Use synthetic station addresses so the test can run without local pairing.
cat > "$build_dir/peers.h" <<'HEADER'
#define DETECTOR_MAC {0x02, 0, 0, 0, 0, 1}
#define SERVO_MAC    {0x02, 0, 0, 0, 0, 2}
#define ROUTING_HUB_MAC {0x02, 0, 0, 0, 0, 3}
#ifdef SIM_ROUTED
#define MQ2_SERVO_MAC SERVO_MAC
#define MQ5_SERVO_MAC SERVO_MAC
#endif
HEADER

cc_args=( -D_XOPEN_SOURCE=700 -std=c11 -Wall -Wextra -Werror -fsanitize=undefined
    -DNETWORK_PEERS_FROM_BUILD -include "$build_dir/peers.h"
    -I "$build_dir/include" -I tests/sim -I Code/src -I GasSensor/src
    -I Code/components/wireless_stop -I Code/components/local_button
    -I Code/components/position_storage -I Code/components/servo_control )
cc_exe=${CC:-cc}
modes=(legacy routed)
integration=false
if [[ ${1:-} == --hub-integration ]]; then
    integration=true
    modes=(routed)
fi

bridge_symbols=(dashboard_bridge_start dashboard_bridge_receive dashboard_bridge_enable_motor_broadcast
                dashboard_bridge_update_motor dashboard_bridge_next_valve_event dashboard_bridge_report_route)
for mode in "${modes[@]}"; do
    mode_args=()
    if [[ $mode == routed ]]; then mode_args=(-DSIM_ROUTED); fi
    roles=(detector servo)
    if $integration; then
        mode_args+=(-DSIM_HUB_INTEGRATION)
        roles+=(hub)
    fi
    for role in "${roles[@]}"; do
        defines=()
        # Compile each copy with independent transport and button state.
        for name in esp_now_stop_init esp_now_stop_send esp_now_stop_receive \
            stop_button_init stop_button_level stop_button_pressed_event; do
            defines+=("-D${name}=${role}_${name}")
        done
        "$cc_exe" "${cc_args[@]}" "${mode_args[@]}" "${defines[@]}" -c Code/components/wireless_stop/esp_now_stop.c \
            -o "$build_dir/${role}_radio.o"
        if [[ $role != hub ]]; then
            "$cc_exe" "${cc_args[@]}" "${mode_args[@]}" "${defines[@]}" -c Code/components/local_button/stop_button.c \
                -o "$build_dir/${role}_button.o"
        fi
        case "$role" in
            detector) app=GasSensor/src/main.c ;;
            servo) app=Code/src/controller.c ;;
            hub) app=SensorHub/src/main.c; defines+=(-Dapp_main=hub_app_main) ;;
        esac
        if $integration && [[ $role != detector ]]; then
            for name in "${bridge_symbols[@]}"; do defines+=("-D${name}=${role}_${name}"); done
            io_defines=()
            if [[ $role == servo ]]; then
                io_defines=(-Dprintf=sim_motor_printf -Dputs=sim_motor_puts -Dfflush=sim_motor_fflush -Dread=sim_motor_read)
            fi
            "$cc_exe" "${cc_args[@]}" "${mode_args[@]}" "${defines[@]}" "${io_defines[@]}" \
                -c Code/components/wireless_stop/dashboard_bridge.c -o "$build_dir/${role}_bridge.o"
        fi
        "$cc_exe" "${cc_args[@]}" "${mode_args[@]}" "${defines[@]}" -c "$app" -o "$build_dir/${role}_app.o"
    done

    "$cc_exe" "${cc_args[@]}" "${mode_args[@]}" "$build_dir/"*.o tests/sim/network_board_sim.c \
        Code/components/position_storage/position_memory.c Code/components/wireless_stop/stop_protocol.c \
        Code/src/remote_stop.c GasSensor/src/detector_link.c GasSensor/src/gas_alarm.c \
        -o "$build_dir/network_board_sim"
    if $integration; then
        python3 -B tests/hub_integration.py "$build_dir/network_board_sim"
    else
        "$build_dir/network_board_sim"
    fi
done
