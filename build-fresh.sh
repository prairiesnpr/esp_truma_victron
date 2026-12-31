#!/bin/bash
# Always configure from sdkconfig.defaults so old pin values cannot survive.
set -e
cd "$(dirname "$0")"

if ! command -v idf.py >/dev/null 2>&1 || [ -z "$IDF_PATH" ]; then
    if [ -n "$IDF_PATH" ] && [ -f "$IDF_PATH/export.sh" ]; then
        . "$IDF_PATH/export.sh" >/dev/null
    fi
fi
if ! command -v idf.py >/dev/null 2>&1; then
    echo "idf.py not found. Source the ESP-IDF export.sh first." >&2
    exit 1
fi

rm -f sdkconfig sdkconfig.old
idf.py set-target esp32s3
idf.py build
