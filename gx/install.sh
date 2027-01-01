#!/bin/sh
set -e

BRIDGE_URL="${BRIDGE_URL:-http://172.26.26.1}"
INSTALL_DIR="/data/truma-victron-dbus"
SVC_DIR="$INSTALL_DIR/service"
SVC_LINK="/service/truma-victron-dbus"
RC_LOCAL="/data/rc.local"
RC_LINE="ln -sf $SVC_DIR $SVC_LINK"

echo "Installing Truma D-Bus driver from $BRIDGE_URL ..."
mkdir -p "$SVC_DIR/log"

wget -qO "$INSTALL_DIR/dbus_truma.py" "$BRIDGE_URL/gx/dbus_truma.py"
wget -qO "$SVC_DIR/run" "$BRIDGE_URL/gx/run"
chmod 755 "$INSTALL_DIR/dbus_truma.py" "$SVC_DIR/run"

cat > "$SVC_DIR/log/run" <<'EOF'
#!/bin/sh
exec multilog t s25000 n4 /var/log/truma-victron-dbus
EOF
chmod 755 "$SVC_DIR/log/run"

if [ ! -f "$RC_LOCAL" ]; then
    printf '#!/bin/sh
' > "$RC_LOCAL"
    chmod 755 "$RC_LOCAL"
fi

if ! grep -qF "$SVC_LINK" "$RC_LOCAL"; then
    printf '%s
' "$RC_LINE" >> "$RC_LOCAL"
fi

ln -sfn "$SVC_DIR" "$SVC_LINK"
if command -v svc >/dev/null 2>&1; then
    svc -t "$SVC_LINK" 2>/dev/null || true
fi

echo "Installed. Service: $SVC_LINK"
echo "Logs: /var/log/truma-victron-dbus/current"
