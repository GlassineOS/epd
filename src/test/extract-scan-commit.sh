#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright GlassineOS contributors
# glassine-epdd-desktop.c's scan + commit and their helpers (changed_row ... the end of
# commit) for scan-commit-test.c
# the daemon's array sizes, which the extract uses (the tests define PW and PH)
printf '#ifndef PW_MAX\n#define PW_MAX PW\n#define PH_MAX PH\n#endif\n'
awk '
/^\/\* visibly changed \(the panel/ { on = 1 }
on { print }
on && /^static long commit\(const frame/ { last = 1 }
last && /^}/ { exit }
' "$1"
