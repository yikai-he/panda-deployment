#!/usr/bin/env bash
# Passive snapshots only. No robot connection or scheduling changes.
set -eu
nic=${1:?Usage: bash opti_timing.sh NIC controller_PID [seconds]}
pid=${2:?controller PID required}
seconds=${3:-30}
[[ $pid =~ ^[1-9][0-9]*$ && $seconds =~ ^[1-9][0-9]*$ && -d /sys/class/net/$nic/statistics ]] || exit 2
uname -r
printf 'kernel realtime flag: '
cat /sys/kernel/realtime 2>/dev/null || echo unknown
snapshot() {
    date -Ins
    ps -L -p "$pid" -o pid,tid,cls,rtprio,pri,psr,comm
    for task in /proc/"$pid"/task/*; do
        awk -v tid="${task##*/}" '{print "tid",tid,"cpu_ns",$1,"runqueue_wait_ns",$2,"slices",$3}' "$task/schedstat" || true
    done
    for key in rx_errors rx_dropped rx_missed_errors tx_errors tx_dropped; do
        printf '%s %s\n' "$key" "$(cat "/sys/class/net/$nic/statistics/$key")"
    done
    grep '^Udp:' /proc/net/snmp
}
snapshot
sleep "$seconds"
snapshot
