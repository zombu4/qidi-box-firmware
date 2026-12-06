#!/bin/sh
# This script checks for a broken Ubuntu 18.04 arm-none-eabi-gcc compile

# Usage: check-gcc.sh <linked elf> <compiled object>. The Makefile passes
# klipper.elf and compile_time_request.o.
f1="$1"
f2="$2"

# Read the ARM ISA use attribute of both files.
s1=`readelf -A "$f1" | grep "Tag_ARM_ISA_use"`
s2=`readelf -A "$f2" | grep "Tag_ARM_ISA_use"`

# If the attributes differ, report the compiler problem, delete the elf so the
# build fails, and exit with status 99.
if [ "$s1" != "$s2" ]; then
    echo ""
    echo "ERROR: The compiler failed to correctly compile Klipper"
    echo "It will be necessary to upgrade the compiler"
    echo "See: https://bugs.launchpad.net/ubuntu/+source/newlib/+bug/1767223"
    echo ""
    rm -f "$f1"
    exit 99
fi
