#!/usr/bin/env bash
set -euo pipefail

repo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd -- "$repo_root"

usb_port=
http_port=8081
label_path=
hub_mac=
simulate=false
browser=(--open-browser)
usage() {
    printf '%s\n' 'Usage: bash start-dashboard.sh [--port PORT] [--http-port PORT] [--labels FILE] [--no-browser] [--flash-hub MAC]' \
        '       bash start-dashboard.sh --test' \
        'Use --flash-hub MAC to build and upload SensorHub before starting the dashboard.'
}

while (($#)); do
    case "$1" in
        --port|--http-port|--labels|--flash-hub)
            if (($# < 2)) || [[ $2 == --* ]]; then
                printf 'Missing value for %s\n' "$1" >&2
                exit 2
            fi
            case "$1" in
                --port) usb_port=$2 ;;
                --http-port) http_port=$2 ;;
                --labels) label_path=$2 ;;
                --flash-hub) hub_mac=$2 ;;
            esac
            shift 2
            ;;
        --no-browser) browser=(); shift ;;
        --test) simulate=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done

if [[ -n $hub_mac && ! $hub_mac =~ ^([[:xdigit:]]{2}:){5}[[:xdigit:]]{2}$ ]]; then
    printf '%s\n' 'Give --flash-hub the hub station MAC in aa:bb:cc:dd:ee:ff format.' >&2
    exit 2
fi

if $simulate; then
    if [[ -n $hub_mac ]]; then
        printf '%s\n' 'Run --test and --flash-hub separately.' >&2
        exit 2
    fi
    case "${OSTYPE:-}" in
        msys*|cygwin*)
            if ! command -v wsl.exe >/dev/null; then
                printf '%s\n' 'The simulation requires WSL or a Linux Bash shell with a C compiler and Python 3.' >&2
                exit 1
            fi
            exec wsl.exe -- bash tests/run_network_sim.sh --hub-integration ;;
        *) exec bash tests/run_network_sim.sh --hub-integration ;;
    esac
fi

path_converter=
case "${OSTYPE:-}" in
    msys*|cygwin*) path_converter=cygpath ;;
    *)
        if [[ -n ${WSL_DISTRO_NAME:-}${WSL_INTEROP:-} ]]; then path_converter=wslpath; fi
        ;;
esac

server_script="$repo_root/Dashboard/server.py"
if [[ -n $path_converter ]]; then
    windows_profile=${USERPROFILE:-}
    if [[ -z $windows_profile ]]; then
        windows_profile=$(powershell.exe -NoProfile -Command '$env:USERPROFILE')
        windows_profile=${windows_profile//$'\r'/}
    fi
    platformio_home=$("$path_converter" -u "$windows_profile")/.platformio
    python_path="$platformio_home/penv/Scripts/python.exe"
    if [[ -f $python_path ]]; then
        python=("$python_path")
    elif command -v py.exe >/dev/null; then
        python=(py.exe -3)
    elif command -v python.exe >/dev/null; then
        python=(python.exe)
    else
        printf '%s\n' 'Windows Python 3 is required to open the hub COM port.' >&2
        exit 1
    fi
    server_script=$("$path_converter" -w "$server_script")
    if [[ -n $label_path ]]; then label_path=$("$path_converter" -aw "$label_path"); fi
    usb_port=${usb_port:-COM8}
else
    python=(python3)
    usb_port=${usb_port:-/dev/ttyUSB0}
fi

if [[ -n $hub_mac ]]; then
    hub_project="$repo_root/SensorHub"
    if [[ -n $path_converter ]]; then
        pio=("$platformio_home/penv/Scripts/platformio.exe")
        esp_tool=("$platformio_home/packages/tool-esptool/esptool.exe")
        hub_project=$("$path_converter" -w "$hub_project")
    else
        pio=(pio)
        esp_tool=(esptool)
    fi
    if ! command -v "${pio[0]}" >/dev/null; then
        printf '%s\n' 'PlatformIO is required for --flash-hub.' >&2
        exit 1
    fi
    "${pio[@]}" run -d "$hub_project" -e esp32dev
    if ! command -v "${esp_tool[0]}" >/dev/null; then
        printf '%s\n' 'esptool is required to verify the hub MAC before uploading.' >&2
        exit 1
    fi

    identity=$("${esp_tool[@]}" --chip esp32 --port "$usb_port" read-mac)
    found_mac=
    while IFS= read -r line; do
        if [[ ${line,,} =~ ^mac:[[:space:]]+(([[:xdigit:]]{2}:){5}[[:xdigit:]]{2}) ]]; then
            found_mac=${BASH_REMATCH[1]}
        fi
    done <<< "$identity"
    if [[ $found_mac != "${hub_mac,,}" ]]; then
        printf 'Expected hub %s on %s, found %s. Upload cancelled.\n' "$hub_mac" "$usb_port" "${found_mac:-no MAC}" >&2
        exit 1
    fi
    "${pio[@]}" run -d "$hub_project" -e esp32dev -t nobuild -t upload --upload-port "$usb_port"
fi

labels=()
if [[ -n $label_path ]]; then labels=(--labels "$label_path"); fi
exec "${python[@]}" -B "$server_script" --port "$usb_port" --http-port "$http_port" \
    "${browser[@]}" "${labels[@]}"
