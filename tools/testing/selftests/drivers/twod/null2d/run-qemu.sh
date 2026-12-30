#!/bin/bash
# SPDX-License-Identifier: GPL-2.0
#
# Run every null2d arm on an arm64 QEMU virt machine (TCG) and print the
# RESULT lines. Needs qemu-system-aarch64, dtc, cpio, gzip and
# aarch64-linux-gnu-gcc with a static libc; no root, no board.
#
#   run-qemu.sh <Image> <null2d.ko> [<twod_core.ko>|-] [<timeout-seconds>]
#
# NULL2D_ARMS=<arm>[,<arm>...] runs only those arms (null2d_arm_names[] in
# null2d.c), so the suite can be split over several machines at once. k5 kills
# the engines: name it last.
#
# The kernel is one with CONFIG_DRM_TWOD_NULL=m (kernel/configs/twod-null.config);
# twod_core.ko is needed only when the core is a module ("-": built in).
# QEMU's own virt device tree gets two null2d engines (atomic slot, and atomic
# chain of depth 4) and a test client for each. The work dir
# is kept: its console.log is the run's record.
# scratch-keep: console.log is the run's record, read after the run
set -eu

if [ $# -lt 2 ]; then
	echo "usage: $0 <Image> <null2d.ko> [<twod_core.ko>|-] [<timeout-seconds>]" >&2
	exit 2
fi
IMAGE=$(realpath "$1")
NULL_KO=$(realpath "$2")
CORE_KO=${3:--}
TMO=${4:-900}
HERE=$(dirname "$(realpath "$0")")
MACH=(-M virt -cpu cortex-a57 -smp 2 -m 1024)


WORK=$(mktemp -d "${TMPDIR:-/tmp}/null2d-qemu-XXXXXX")
echo "work dir: $WORK"

qemu-system-aarch64 "${MACH[@]}" -machine dumpdtb="$WORK/virt.dtb" -nographic > /dev/null
dtc -q -I dtb -O dts -o "$WORK/virt.dts" "$WORK/virt.dtb"
cat "$HERE/null2d.dtsi" >> "$WORK/virt.dts"
dtc -q -I dts -O dtb -o "$WORK/virt-null2d.dtb" "$WORK/virt.dts"

mkdir -p "$WORK/rootfs/dev" "$WORK/rootfs/proc" "$WORK/rootfs/sys"
aarch64-linux-gnu-gcc -static -O2 -Wall -o "$WORK/rootfs/init" "$HERE/init.c"
[ "$CORE_KO" = - ] || cp "$CORE_KO" "$WORK/rootfs/twod_core.ko"
cp "$NULL_KO" "$WORK/rootfs/null2d.ko"
(cd "$WORK/rootfs" && find . | cpio -o -H newc --quiet | gzip > "$WORK/initramfs.cpio.gz")

timeout --kill-after=10 "$TMO" qemu-system-aarch64 "${MACH[@]}" -nographic -no-reboot \
	-kernel "$IMAGE" -initrd "$WORK/initramfs.cpio.gz" -dtb "$WORK/virt-null2d.dtb" \
	-append "console=ttyAMA0 panic=-1 loglevel=7${NULL2D_ARMS:+ null2d_arms=$NULL2D_ARMS}" | tee "$WORK/console.log"
echo "console log: $WORK/console.log"
