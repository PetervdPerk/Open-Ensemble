#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
# Formatting check with the pinned tools (python3 -m pip install --user clang-format==23.1.5 ruff==0.17.6);
# a tool that is absent or at another version is skipped, and the check fails when neither runs.
cd "$(dirname "$0")/.." || exit 1
ran=0
if clang-format --version 2>/dev/null | grep -q 'version 23\.1\.5$'; then
    clang-format --dry-run -Werror firmware/main/*.[ch] tests/*.[ch] || exit 1
    ran=1
else
    echo 'clang-format 23.1.5 not installed: C check skipped'
fi
if ruff --version 2>/dev/null | grep -q '^ruff 0\.17\.6$'; then
    ruff format --check tools/*.py tests/*.py || exit 1
    ran=1
else
    echo 'ruff 0.17.6 not installed: Python check skipped'
fi
[ "$ran" = 1 ]
