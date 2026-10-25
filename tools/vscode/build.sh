#!/usr/bin/env bash
# Build micro T-Kernel firmware from VS Code (runs inside WSL).
# Usage: bash tools/vscode/build.sh [make options]   e.g.  TEST=1   or   clean
set -e
cd "$(dirname "$0")/../../build_make"

# --- Pico C SDK: use $PICO_SDK_PATH, else ~/pico/pico-sdk, else the one the
#     Raspberry Pi Pico VS Code extension installed in C:\Users\<you>\.pico-sdk
if [ -z "$PICO_SDK_PATH" ] || [ ! -f "$PICO_SDK_PATH/pico_sdk_init.cmake" ]; then
	PICO_SDK_PATH=""
	for c in "$HOME/pico/pico-sdk" $(ls -d /mnt/c/Users/*/.pico-sdk/sdk/* 2>/dev/null | sort -V -r); do
		if [ -f "$c/pico_sdk_init.cmake" ]; then PICO_SDK_PATH="$c"; break; fi
	done
fi
if [ -z "$PICO_SDK_PATH" ]; then
	echo "ERROR: Pico SDK not found. In WSL run:"
	echo "  mkdir -p ~/pico && cd ~/pico && git clone --branch 2.2.0 https://github.com/raspberrypi/pico-sdk.git"
	echo "  cd pico-sdk && git submodule update --init lib/tinyusb lib/cyw43-driver"
	exit 1
fi
export PICO_SDK_PATH
for sub in lib/tinyusb/src/tusb.h lib/cyw43-driver/src/cyw43.h; do
	if [ ! -f "$PICO_SDK_PATH/$sub" ]; then
		echo "ERROR: $PICO_SDK_PATH is missing ${sub%%/src/*}. Run:"
		echo "  cd \"$PICO_SDK_PATH\" && git submodule update --init lib/tinyusb lib/cyw43-driver"
		exit 1
	fi
done

# --- Tools
missing=""
command -v make >/dev/null || missing="$missing make"
command -v c++  >/dev/null || missing="$missing g++"
if ! command -v arm-none-eabi-gcc >/dev/null; then
	tc=$(ls -d "$HOME"/tools/arm-gnu-toolchain-*/bin 2>/dev/null | sort -V | tail -1)
	if [ -n "$tc" ]; then export PATH="$tc:$PATH"; else missing="$missing gcc-arm-none-eabi"; fi
fi
if [ -n "$missing" ]; then
	echo "ERROR: missing tools:$missing"
	echo "  In WSL run:  sudo apt update && sudo apt install -y$missing"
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
make -j"$(nproc)" "$@"
