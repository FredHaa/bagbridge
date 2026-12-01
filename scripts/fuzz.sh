#!/usr/bin/env bash
# Runs the libFuzzer targets of bagbridge_core (built with -DBAGBRIDGE_FUZZ=ON).
#
#   scripts/fuzz.sh <build dir> [seconds per target, default 60] [target...]
#
# Targets: bag_reader msg_parser translator (default: all). New interesting inputs go to
# out/fuzz/<target>/corpus, crashes to out/fuzz/<target>/. A crash should be copied to
# src/bagbridge_core/fuzz/regressions/<target>/ with the fix, so the test suite replays it.
set -euo pipefail
cd "$(dirname "$0")/.."

build=$1
secs=${2:-60}
shift $(( $# >= 2 ? 2 : $# ))
targets=("$@")
[ ${#targets[@]} -eq 0 ] && targets=(bag_reader msg_parser translator)

status=0
for t in "${targets[@]}"; do
  out=out/fuzz/$t
  mkdir -p "$out/corpus"
  dirs=("$out/corpus" "$build/fuzz_corpus/$t")
  [ -d "src/bagbridge_core/fuzz/regressions/$t" ] && dirs+=("src/bagbridge_core/fuzz/regressions/$t")
  echo "=== fuzz_$t for ${secs}s"
  if ! "$build/fuzz_$t" "${dirs[@]}" -max_total_time="$secs" -timeout=10 -rss_limit_mb=2048 \
       -max_len=65536 -print_final_stats=1 -artifact_prefix="$out/" 2>&1 | tail -n 25; then
    status=1
  fi
done
exit $status
