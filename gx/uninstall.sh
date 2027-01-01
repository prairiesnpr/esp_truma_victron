#!/bin/sh
set -e

INSTALL_DIR="/data/truma-victron-dbus"
SVC_LINK="/service/truma-victron-dbus"
RC_LOCAL="/data/rc.local"

echo "Uninstalling Truma D-Bus driver ..."
if [ -L "$SVC_LINK" ] || [ -d "$SVC_LINK" ]; then
    if command -v svc >/dev/null 2>&1; then
        svc -dx "$SVC_LINK" "$SVC_LINK/log" 2>/dev/null || true
    fi
    rm -f "$SVC_LINK"
fi

if [ -f "$RC_LOCAL" ]; then
    TMP_RC="$RC_LOCAL.tmp.$$"
    grep -vF "$SVC_LINK" "$RC_LOCAL" > "$TMP_RC" || true
    mv "$TMP_RC" "$RC_LOCAL"
    chmod 755 "$RC_LOCAL"
fi

rm -rf "$INSTALL_DIR"
echo "Uninstalled."
