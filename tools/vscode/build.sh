#!/usr/bin/env bash
# Build micro T-Kernel firmware from VS Code (macOS, Linux or WSL).
# Usage: bash tools/vscode/build.sh [make options]   e.g.  TEST=1   or   clean
set -e
cd "$(dirname "$0")/../../build_make"

# --- Pico C SDK: explicit environment, local SDK, then extension installs.
# Prefer the tested 2.3.1 extension SDK before other installed versions.
if [ -z "$PICO_SDK_PATH" ] || [ ! -f "$PICO_SDK_PATH/pico_sdk_init.cmake" ]; then
	PICO_SDK_PATH=""
	for c in "$HOME/pico/pico-sdk" "$HOME/.pico-sdk/sdk/2.3.1" "$HOME"/.pico-sdk/sdk/* /mnt/c/Users/*/.pico-sdk/sdk/*; do
		if [ -f "$c/pico_sdk_init.cmake" ]; then PICO_SDK_PATH="$c"; break; fi
	done
fi
if [ -z "$PICO_SDK_PATH" ]; then
	echo "ERROR: Pico SDK not found. Install it with the Pico extension or run:"
	echo "  mkdir -p ~/pico && cd ~/pico && git clone --branch 2.2.0 https://github.com/raspberrypi/pico-sdk.git"
	echo "  cd pico-sdk && git submodule update --init lib/tinyusb lib/cyw43-driver"
	exit 1
fi
export PICO_SDK_PATH
for sub in lib/tinyusb/src/tusb.h lib/cyw43-driver/src/cyw43.h lib/lwip/src/core/init.c; do
	if [ ! -f "$PICO_SDK_PATH/$sub" ]; then
		echo "ERROR: $PICO_SDK_PATH is missing ${sub%%/src/*}. Run:"
		echo "  cd \"$PICO_SDK_PATH\" && git submodule update --init lib/tinyusb lib/cyw43-driver lib/lwip"
		exit 1
	fi
done

# --- Tools
missing=""
command -v make >/dev/null || missing="$missing make"
command -v c++  >/dev/null || missing="$missing g++"
if ! command -v arm-none-eabi-gcc >/dev/null; then
	for tc in "$HOME/.pico-sdk/toolchain/15_2_Rel1/bin" "$HOME"/.pico-sdk/toolchain/*/bin "$HOME"/tools/arm-gnu-toolchain-*/bin; do
		if [ -x "$tc/arm-none-eabi-gcc" ]; then export PATH="$tc:$PATH"; break; fi
	done
	command -v arm-none-eabi-gcc >/dev/null || missing="$missing gcc-arm-none-eabi"
fi
if [ -n "$missing" ]; then
	echo "ERROR: missing tools:$missing"
	echo "  Linux/WSL: sudo apt update && sudo apt install -y$missing"
	echo "  macOS: install Xcode command-line tools and the Pico extension's Arm toolchain."
	exit 1
fi

# Objects remember the SDK path they were built with (.d files).  If the
# SDK changed (different PC, WSL vs another Linux, new SDK version), make
# the makefile discard every object by invalidating its build profile.
stamp=tools/.sdk_path
if [ "$(cat "$stamp" 2>/dev/null)" != "$PICO_SDK_PATH" ]; then
	rm -f .build_profile
	echo "$PICO_SDK_PATH" > "$stamp"
	echo "SDK path changed: full rebuild"
fi

echo "SDK:      $PICO_SDK_PATH"
echo "Compiler: $(command -v arm-none-eabi-gcc)"
echo "make $*"
if command -v nproc >/dev/null; then
	jobs=$(nproc)
elif command -v sysctl >/dev/null; then
	jobs=$(sysctl -n hw.ncpu)
else
	jobs=8
fi
make -j"$jobs" "$@"
# Keep the canonical mtk3pico_smp1_usb_cdc_wifi.uf2 alias updated for default
# non-test lwIP/MQTT builds so drag-and-drop flashing never grabs a stale file.
if [ -f mtk3pico_smp1_usb_cdc_wifi_lwip_mqtt.uf2 ] && [[ " $* " != *" TEST=1 "* ]]; then
	cp -f mtk3pico_smp1_usb_cdc_wifi_lwip_mqtt.uf2 mtk3pico_smp1_usb_cdc_wifi.uf2
fi
