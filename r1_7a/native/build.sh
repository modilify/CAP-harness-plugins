#!/bin/sh
# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

# Build in place on Linux, e.g. CXX=aarch64-linux-gnu-g++ sh native/build.sh
set -eu
cd "$(dirname "$0")"
cxx=${CXX:-g++}
case "$("$cxx" -dumpmachine)" in
    x86_64*linux*) arch=x86_64 ;;
    aarch64*linux*) arch=aarch64 ;;
    *) echo 'R1-7A requires a Linux x86_64 or aarch64 toolchain' >&2; exit 1 ;;
esac
"$cxx" -std=c++17 -Wall -Wextra -O2 -fPIC -shared -pthread -Iinclude \
    bridge.cpp "$arch/libmotor_controller.so.0" -Wl,-z,defs,-z,now,-rpath,'$ORIGIN' \
    -o "$arch/libr1_7a.so.new"
mv "$arch/libr1_7a.so.new" "$arch/libr1_7a.so"
