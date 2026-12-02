#!/bin/bash
# Build the firmware for publishing (docs/firmware, the web installer, GitHub
# releases) without this machine's Wi-Fi: SSID and password go back to their
# Kconfig defaults ("myssid", which the board takes as not set, so it starts
# its own access point for setup).  The usual build/ keeps sdkconfig.local's
# Wi-Fi for flashing our own boards.  The images are searched for the real
# SSID and password before anything is copied.
#
#   source ~/esp/esp-idf/export.sh && tools/release.sh
set -euo pipefail
cd "$(dirname "$0")/.."

OUT=build-release
mkdir -p "$OUT"

# The project's configuration with the Wi-Fi reset to the defaults
[ -f sdkconfig ] || idf.py reconfigure >/dev/null
sed -e 's/^CONFIG_WIFI_SSID=.*/CONFIG_WIFI_SSID="myssid"/' \
    -e 's/^CONFIG_WIFI_PASSWORD=.*/CONFIG_WIFI_PASSWORD="mypassword"/' \
    sdkconfig > "$OUT/sdkconfig"

idf.py -B "$OUT" -D SDKCONFIG="$OUT/sdkconfig" build

grep -q '^CONFIG_WIFI_SSID="myssid"$' "$OUT/sdkconfig" || { echo "Wi-Fi SSID is set in $OUT/sdkconfig"; exit 1; }

PARTS=("$OUT/bootloader/bootloader.bin" "$OUT/partition_table/partition-table.bin"
       "$OUT/ota_data_initial.bin" "$OUT/esp32fdm.bin")

# This machine's Wi-Fi must not be in any image
for key in CONFIG_WIFI_SSID CONFIG_WIFI_PASSWORD; do
    for f in sdkconfig sdkconfig.local; do
        [ -f "$f" ] || continue
        val=$(sed -n "s/^$key=\"\(.*\)\"$/\1/p" "$f")
        case "$val" in ""|myssid|mypassword) continue ;; esac
        for p in "${PARTS[@]}"; do
            if grep -qaF -- "$val" "$p"; then
                echo "$key from $f found in $p: not publishing"
                exit 1
            fi
        done
    done
done

VERSION=$(sed -n 's/^#define FW_VERSION "\(.*\)"/\1/p' main/version.h)
cp "${PARTS[@]}" docs/firmware/
# Only the version line, so the file keeps its layout
sed -i "s/^\(  \"version\": \"\)[^\"]*\"/\1$VERSION\"/" docs/manifest.json
grep -q "\"version\": \"$VERSION\"" docs/manifest.json || { echo "version not set in docs/manifest.json"; exit 1; }
echo "docs/firmware: $VERSION, build $(strings "$OUT/esp32fdm.bin" | sed -n 's/^<FWBUILD=//p' | head -1)"
