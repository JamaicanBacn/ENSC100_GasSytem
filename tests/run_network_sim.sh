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
cat > "$build_dir/include/network_peers.h" <<'HEADER'
#define DETECTOR_MAC {0x02, 0, 0, 0, 0, 1}
#define SERVO_MAC    {0x02, 0, 0, 0, 0, 2}
HEADER

cc_args=( -D_XOPEN_SOURCE=700 -std=c11 -Wall -Wextra -Werror -fsanitize=undefined
    -I "$build_dir/include" -I tests/sim -I Code/src -I GasSensor/src
    -I Code/components/wireless_stop -I Code/components/local_button
    -I Code/components/display -I Code/components/position_storage -I Code/components/servo_control )
cc_exe=${CC:-cc}
for role in detector servo; do
    defines=()
    # Compile each copy with independent transport and button state.
    for name in esp_now_stop_init esp_now_stop_send esp_now_stop_receive \
        stop_button_init stop_button_level stop_button_pressed_event; do
        defines+=("-D${name}=${role}_${name}")
    done
    "$cc_exe" "${cc_args[@]}" "${defines[@]}" -c Code/components/wireless_stop/esp_now_stop.c \
        -o "$build_dir/${role}_radio.o"
    "$cc_exe" "${cc_args[@]}" "${defines[@]}" -c Code/components/local_button/stop_button.c \
        -o "$build_dir/${role}_button.o"
    app=Code/src/controller.c
    if [[ $role == detector ]]; then app=GasSensor/src/main.c; fi
    "$cc_exe" "${cc_args[@]}" "${defines[@]}" -c "$app" -o "$build_dir/${role}_app.o"
done

"$cc_exe" "${cc_args[@]}" "$build_dir/"*.o tests/sim/network_board_sim.c \
    Code/components/position_storage/position_memory.c Code/components/wireless_stop/stop_protocol.c \
    Code/src/remote_stop.c GasSensor/src/detector_link.c GasSensor/src/gas_alarm.c \
    -o "$build_dir/network_board_sim"
"$build_dir/network_board_sim"
