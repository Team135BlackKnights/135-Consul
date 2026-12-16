#!/bin/bash
set -eu
cd "$(dirname "$0")"
./gradlew classes
output=$(mktemp)
./gradlew run >"$output" 2>&1 &
simulator=$!
finish() {
    kill "$simulator" 2>/dev/null || true
    wait "$simulator" 2>/dev/null || true
    cat "$output"
    rm -f "$output"
}
trap finish EXIT
for ((second = 0; second < 30; second++)); do
    if ! kill -0 "$simulator" 2>/dev/null || grep -Eq 'Unhandled exception|Program Crash|robot program quit unexpectedly' "$output"; then
        exit 1
    fi
    sleep 1
done
grep -q 'Robot program startup complete' "$output"
