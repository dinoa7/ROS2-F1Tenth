#!/bin/bash
# Run every test in the workspace, simulator tests included, and print the
# results. Exit code is non-zero if anything failed.
#
#   docker compose run --rm test
set -o pipefail
cd /sim_ws
export F1TENTH_REQUIRE_SIM=1
colcon test --packages-skip f1tenth_gym_ros \
    --event-handlers console_direct+ --return-code-on-test-failure
status=$?
colcon test-result --verbose || status=1
exit $status
