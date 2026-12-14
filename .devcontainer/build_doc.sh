#!/bin/bash
# Generate the Doxygen documentation of explorer_stack's C++ packages, and optionally serve it.
#
# Usage: build_doc [--serve [PORT]]
#   --serve [PORT]   after generating, serve the HTML on http://localhost:PORT (default 8000)
#
# Meant for the dev container, where explorer_stack lives in $ROS_WS/explorer_stack.
# Elsewhere, run `doxygen docs/Doxyfile` from the explorer_stack folder.

set -eo pipefail

serve=false
if [[ "${1:-}" == "--serve" ]]; then
  serve=true
  port="${2:-8000}"
elif [[ -n "${1:-}" ]]; then
  echo "Usage: build_doc [--serve [PORT]]" >&2
  exit 1
fi

stack_dir="${ROS_WS:?ROS_WS is not set}/explorer_stack"

for tool in doxygen dot; do
  if ! command -v "$tool" >/dev/null; then
    echo "'$tool' is not installed: sudo apt install doxygen graphviz" >&2
    exit 1
  fi
done

cd "$stack_dir"
out_dir="$stack_dir/docs/doxygen"
mkdir -p "$out_dir"

echo "Generating documentation for $stack_dir ..."
doxygen docs/Doxyfile

warnings=$(grep -c "warning:" "$out_dir/warnings.log" 2>/dev/null || true)
echo "Done: $out_dir/html/index.html"
if [[ "${warnings:-0}" -gt 0 ]]; then
  echo "$warnings Doxygen warnings, see $out_dir/warnings.log"
fi

if $serve; then
  echo "Serving on http://localhost:$port (Ctrl+C to stop)"
  exec python3 -m http.server "$port" --bind 127.0.0.1 --directory "$out_dir/html"
fi
