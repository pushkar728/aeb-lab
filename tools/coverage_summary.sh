#!/usr/bin/env bash
# Prints line coverage per src/ file; exits 1 if the src/ total is below MIN.
set -euo pipefail
REPORT="${1:-bazel-out/_coverage/_coverage_report.dat}"
MIN="${2:-80}"
awk -F: -v min="$MIN" '
/^SF:/ {f=$2}
/^LF:/ {lf[f]+=$2}
/^LH:/ {lh[f]+=$2}
END {
  for (k in lf) if (lf[k]>0 && k ~ /^src\//) {
    printf "%-28s %5.1f%%  (%d/%d lines)\n", k, 100*lh[k]/lf[k], lh[k], lf[k]
    tlf+=lf[k]; tlh+=lh[k]
  }
  if (tlf==0) { print "no src/ coverage data found"; exit 1 }
  pct = 100*tlh/tlf
  printf "TOTAL src/                   %5.1f%%  (%d/%d lines)\n", pct, tlh, tlf
  if (pct < min) { printf "FAIL: coverage below %d%%\n", min; exit 1 }
}' "$REPORT" | sort
