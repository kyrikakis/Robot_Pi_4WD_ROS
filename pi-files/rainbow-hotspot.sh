#!/bin/bash
# Wi-Fi fallback: when the Pi cannot join a saved Wi-Fi network, it opens its own
# (the NetworkManager profile "rainbow-hotspot", 10.42.0.1, made once by hand: see the
# README). While the hotspot is up and nobody is on it, it looks for a saved network
# every few minutes and goes back to it when one is in range. Phones on the hotspot
# are never dropped for that look. While the phone page switches networks
# (rainbow_web/wifi.py) it leaves the Wi-Fi alone: $HOLD exists. It saves the networks
# it sees in $SCAN for the page (NetworkManager does not scan while the hotspot is up).
# Installed on the Pi host by pi-files/rainbow-hotspot.service (see the README).

AP="${AP:-rainbow-hotspot}"
IFACE="${IFACE:-wlan0}"
GRACE="${GRACE:-60}"     # not on a network (boot, a page switch that failed): the hotspot after (s)
LOST="${LOST:-240}"      # a network it was on lost for this long: the hotspot (s)
RETRY="${RETRY:-300}"    # on the hotspot: how often to look for a saved network (s)
HOLD=/run/rainbow-hotspot.hold
SCAN=/run/rainbow-wifi-scan.txt

log() { echo "$*"; }

active() {   # the connection on $IFACE, if it is fully up
    local state con
    state=$(nmcli -g GENERAL.STATE dev show "$IFACE" 2>/dev/null)
    con=$(nmcli -g GENERAL.CONNECTION dev show "$IFACE" 2>/dev/null)
    case "$state" in 100*) echo "$con" ;; esac
}

hotspot_up() {
    log "no saved Wi-Fi network: opening the hotspot ($AP)"
    nmcli --wait 30 con up "$AP" ifname "$IFACE" >/dev/null || log "hotspot failed to start"
}

save_scan() {   # the networks NetworkManager sees, for the phone page
    nmcli -t -f SSID,SIGNAL,SECURITY dev wifi list ifname "$IFACE" > "$SCAN.tmp" 2>/dev/null \
        && mv "$SCAN.tmp" "$SCAN"
}

nobody_on_it() {   # no phone on the hotspot (unsure, e.g. no iw: someone is)
    local out
    out=$(iw dev "$IFACE" station dump 2>/dev/null) || return 1
    [ -z "$out" ]
}

held() {   # the page is switching networks (a hold older than 2 min is stale)
    [ -n "$(find "$HOLD" -mmin -2 2>/dev/null)" ]
}

saved_in_range() {   # the first saved Wi-Fi profile whose network is in range
    local visible name type ssid
    save_scan
    visible=$(nmcli -g SSID dev wifi list ifname "$IFACE" 2>/dev/null)
    while IFS=: read -r name type; do
        [ "$type" = 802-11-wireless ] && [ "$name" != "$AP" ] || continue
        ssid=$(nmcli -g 802-11-wireless.ssid con show "$name" 2>/dev/null)
        if [ -n "$ssid" ] && grep -qxF "$ssid" <<< "$visible"; then
            echo "$name"
            return
        fi
    done < <(nmcli -g NAME,TYPE con show)
}

look_for_saved() {   # leave the hotspot briefly; back to it if nothing joins
    log "hotspot idle: looking for a saved network"
    nmcli con down "$AP" >/dev/null 2>&1
    sleep 3
    nmcli dev wifi rescan ifname "$IFACE" >/dev/null 2>&1
    sleep 6
    local name
    name=$(saved_in_range)
    if [ -n "$name" ] && nmcli --wait 45 con up "$name" ifname "$IFACE" >/dev/null 2>&1; then
        log "back on $name"
        return 0
    fi
    [ -n "$(active)" ] && { log "back on $(active)"; return 0; }   # NetworkManager joined one
    hotspot_up
    return 1
}

if ! nmcli -g NAME con show | grep -qxF "$AP"; then
    log "no NetworkManager profile named $AP: nothing to fall back to (see the README)"
    exit 1
fi

now=$(date +%s)
last_ok=$now
limit=$GRACE     # the wait before the hotspot: LOST only after losing a network it was on
ap_since=0
ticks=0
trap 'exit 0' TERM INT

while true; do
    now=$(date +%s)
    con=$(active)
    ticks=$((ticks + 1))
    if held; then
        last_ok=$now
        limit=$GRACE
        ap_since=0
    elif [ "$con" = "$AP" ]; then
        last_ok=$now
        limit=$GRACE
        [ "$ap_since" = 0 ] && ap_since=$now
        if [ $((now - ap_since)) -ge "$RETRY" ]; then
            if nobody_on_it; then
                look_for_saved && last_ok=$(date +%s)
            fi
            ap_since=$(date +%s)
        fi
    elif [ -n "$con" ]; then
        last_ok=$now
        limit=$LOST
        ap_since=0
        [ $((ticks % 6)) = 1 ] && save_scan   # about once a minute
    elif [ $((now - last_ok)) -ge "$limit" ]; then
        hotspot_up
        ap_since=$(date +%s)
    fi
    sleep 10
done
