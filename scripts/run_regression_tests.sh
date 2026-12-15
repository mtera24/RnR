#!/usr/bin/env bash

# RnR offline regression tests (Debug / x64).
# Expected exit codes: 0 = success, 1 = rejection.

set -u

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." || exit 2

exe="./x64/Debug/RnR.exe"

if [[ ! -f "$exe" || ! -x "$exe" ]]; then
    echo "ERROR: Executable not found: $exe"
    exit 2
fi

log=$(mktemp) || exit 2
trap 'rm -f -- "$log"' EXIT

total=0
passed=0
failed=0

# Execute one test and compare its exit code.
run_test() {
    local expected="$1"
    shift

    local actual
    local arg
    local need_file=0
    local kind="NORMAL"

    if [[ "$expected" != 0 ]]; then
        kind="REJECT"
    fi

    total=$((total + 1))

    # Missing input data must never count as a successful rejection.
    for arg in "$@"; do
        if ((need_file)); then
            if [[ ! -f "$arg" ]]; then
                echo "FAIL [$kind] Missing input: $arg"
                failed=$((failed + 1))
                return
            fi
            need_file=0
        elif [[ "$arg" == "--file" ]]; then
            need_file=1
        fi
    done

    "$exe" "$@" >"$log" 2>&1
    actual=$?

    if [[ "$actual" == "$expected" ]]; then
        echo "PASS [$kind] $*"
        passed=$((passed + 1))
    else
        echo "FAIL [$kind] $*"
        echo "Expected: $expected, Actual: $actual"
        cat "$log"
        failed=$((failed + 1))
    fi
}

echo "=== CSV input validation ==="

for name in \
    valid_10001_samples \
    valid_reordered_columns \
    valid_required_only \
    valid_unknown_fields
do
    run_test 0 --test-csv --file "tests/csv/$name.csv"
done

for name in \
    duplicate_column \
    duplicate_time \
    empty_data \
    excessive_amplitude \
    invalid_extra_field \
    invalid_infinity \
    invalid_missing_field \
    invalid_nan \
    invalid_number \
    invalid_start_time \
    invalid_version \
    missing_column \
    negative_amplitude \
    negative_frequency \
    reversed_time
do
    run_test 1 --test-csv --file "tests/csv/$name.csv"
done

echo "=== Resampling ==="

for name in \
    audio_linear \
    audio_linear_boundary \
    audio_mixed \
    event_hold \
    gimbal_hold \
    linear_position \
    max_samples \
    single_sample
do
    run_test 0 --test-resample --file "tests/resample/$name.csv"
done

for name in excessive_samples excessive_event_samples
do
    run_test 1 --test-resample --file "tests/resample/$name.csv"
done

echo "=== CSV writing and protection ==="

for name in \
    valid_10001_samples \
    valid_reordered_columns \
    valid_required_only \
    valid_unknown_fields
do
    run_test 0 --test-write-csv --file "tests/csv/$name.csv"
done

run_test 0 --test-write-csv-unit
run_test 0 --test-csv-input-guard
run_test 0 --test-save-recorded-csv

for name in \
    linear_position \
    audio_linear \
    event_hold \
    gimbal_hold
do
    run_test 0 --test-save-resampled-csv --file "tests/resample/$name.csv"
done

echo "=== Replay safety tests ==="

for lang in en ja
do
    for mode in \
        --test-prepare-replay \
        --test-replay-safety-limits \
        --test-raw-replay-timing \
        --test-resampled-replay-timing \
        --test-replay-audio \
        --test-replay-geometry \
        --test-replay-speed \
        --test-replay-acceleration \
        --test-replay-workspace
    do
        run_test 0 "$mode" --lang "$lang"
    done
done

echo "=== CLI exclusivity ==="

# Workspace test must reject all other modes and file options.
for mode in \
    --record \
    --resample \
    --play \
    --overwrite \
    --test-csv \
    --test-resample \
    --test-prepare-replay \
    --test-replay-safety-limits \
    --test-raw-replay-timing \
    --test-resampled-replay-timing \
    --test-replay-audio \
    --test-replay-geometry \
    --test-replay-speed \
    --test-replay-acceleration \
    --test-write-csv \
    --test-write-csv-unit \
    --test-save-resampled-csv \
    --test-csv-input-guard \
    --test-save-recorded-csv
do
    run_test 1 --test-replay-workspace "$mode"
done

run_test 1 --test-replay-workspace \
    --file tests/csv/valid_required_only.csv

run_test 1 --test-replay-workspace \
    --output "$log"

echo "=== Summary ==="
echo "Total:  $total"
echo "Passed: $passed"
echo "Failed: $failed"

if ((failed != 0)); then
    exit 1
fi

exit 0
