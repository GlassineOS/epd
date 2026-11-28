#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright GlassineOS contributors
# glassine-epdd-desktop.c's scan + commit and their helpers (changed_row ... the end of
# commit) for scan-commit-test.c; the stock-kernel commit_ebuf is left out
awk '
/^\/\* visibly changed \(the panel/ { on = 1 }
/^static long commit_ebuf\(/ { skip = 1 }
on && !skip { print }
skip && /^}/ { skip = 0; next }
on && /^static long commit\(const frame/ { last = 1 }
last && /^}/ { exit }
' "$1"
