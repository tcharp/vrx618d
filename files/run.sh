#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2026 Marc Torlo <github@torlo.de>
#
# Loads the drivers afresh and starts the daemon. The PMI driver takes its
# setup only once after it was loaded, so every start begins with unloading.
#   run.sh [options of vrx618d]   load the drivers, become the daemon
#   run.sh unload                 only unload the drivers
#   touch /var/run/vrx618/takeover before a start: do not load anything,
#                                 take over the line that is up

unload() {
	[ -e /sys/class/dsl_dp/dsl_dp_0/dev_op_cfg_state ] && {
		echo 0 > /sys/class/dsl_dp/dsl_dp_0/dev_op_cfg_state
		sleep 1
	}
	# rmmod takes only one module per call
	for m in dsl_gfast_drv_dp dsl_gfast_drv_pmi dsl_gfast_drv_vrx618_ep; do
		[ -d /sys/module/$m ] && rmmod $m
	done
}

# Taking over a line that is up, asked for once with this file: the daemon
# before has ended without taking the line down (signal USR2, or killed), the
# drivers and the firmware run on. Without a line in showtime the daemon ends
# and the next start is an ordinary one.
TAKEOVER=/var/run/vrx618/takeover
if [ "$1" != unload ] && [ -e $TAKEOVER ]; then
	rm -f $TAKEOVER
	if [ -d /sys/module/dsl_gfast_drv_pmi ] && [ -d /sys/module/dsl_gfast_drv_dp ]; then
		exec /usr/sbin/vrx618d -A "$@"
	fi
fi

unload
[ "$1" = unload ] && exit 0

modprobe drv_ifxos
if ! modprobe dsl_gfast_drv_vrx618_ep || ! modprobe dsl_gfast_drv_pmi; then
	logger -t vrx618-dsl -p daemon.err "loading the drivers failed"
	exit 1
fi
sleep 1
exec /usr/sbin/vrx618d "$@"
