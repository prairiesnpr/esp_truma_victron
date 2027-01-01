#!/bin/sh
if [ -f /data/truma-victron-dbus/config.env ]; then
    . /data/truma-victron-dbus/config.env
fi
export TRUMA_BRIDGE_URL TRUMA_POLL_MS TRUMA_HTTP_TIMEOUT
exec 2>&1
exec /usr/bin/python3 -u /data/truma-victron-dbus/dbus_truma.py
