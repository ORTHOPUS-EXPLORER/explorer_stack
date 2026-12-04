#!/bin/bash
# Check that C++ headers (.h/.hpp) are fully documented with Doxygen.
#
# Usage:
#   scripts/check_cpp_doc.sh --staged   headers staged for commit, in their staged version
#                                       (used by the .githooks/pre-commit hook)
#   scripts/check_cpp_doc.sh BASE_REF   headers changed between BASE_REF and HEAD, in their
#                                       committed version (used by CI), e.g. origin/master
#
# Classes, functions, members, enums... must have a doc comment, and doc comments must match the
# code (e.g. @param names). Tests and third-party code are skipped. Files that aren't changed
# aren't checked, so existing undocumented code elsewhere doesn't fail the check.

set -eo pipefail

# Private members are not required (set to YES to require them)
CHECK_PRIVATE=NO

if [[ $# -ne 1 ]]; then
  echo "Usage: $0 --staged | BASE_REF" >&2
  exit 2
fi
mode="$1"

cd "$(git rev-parse --show-toplevel)"

# Changed C++ headers (added, copied, modified or renamed), minus tests and third-party code
if [[ "$mode" == "--staged" ]]; then
  changed_files() { git diff --cached --name-only --diff-filter=ACMR -- '*.h' '*.hpp'; }
else
  # Three dots: changes on this branch since it diverged from BASE_REF
  changed_files() { git diff --name-only --diff-filter=ACMR "$mode...HEAD" -- '*.h' '*.hpp'; }
fi
mapfile -t headers < <(changed_files | grep -vE '(^|/)(test|tests)/|^libs/qpoases_ros2/' || true)

if [[ ${#headers[@]} -eq 0 ]]; then
  echo "No changed C++ header to check."
  exit 0
fi

if ! command -v doxygen >/dev/null; then
  echo "doxygen is required to check C++ documentation (sudo apt install doxygen)." >&2
  exit 1
fi

tmp_dir="$(mktemp -d)"
trap 'rm -rf "$tmp_dir"' EXIT

# Copy the version to check: the staged one, or the committed one
mkdir -p "$tmp_dir/src"
if [[ "$mode" == "--staged" ]]; then
  git checkout-index --prefix="$tmp_dir/src/" -- "${headers[@]}"
else
  git archive HEAD -- "${headers[@]}" | tar -x -C "$tmp_dir/src"
fi

# Doxygen doesn't check members of an undocumented namespace or file. Give each one found a
# placeholder doc (in a temporary file, never in the repo) so free functions, enums... get checked.
placeholders="$tmp_dir/placeholders.dox"
for header in "${headers[@]}"; do
  printf '/** @file %s\n *  Placeholder added by the documentation check. */\n' "$header"
done >"$placeholders"
grep -rhoE '^\s*(inline\s+)?namespace\s+[A-Za-z_][A-Za-z0-9_:]*' "$tmp_dir/src" |
  awk '{print $NF}' | sort -u |
  sed 's|.*|/** @namespace &\n *  Placeholder added by the documentation check. */|' >>"$placeholders"

# Reuse the project Doxyfile, only overriding what the check needs (later lines win)
{
  cat docs/Doxyfile
  echo "INPUT                = \"$tmp_dir/src\" \"$placeholders\""
  echo "RECURSIVE            = YES"
  echo "EXCLUDE_PATTERNS     ="
  echo "USE_MDFILE_AS_MAINPAGE ="
  echo "STRIP_FROM_PATH      = \"$tmp_dir/src\""
  echo "OUTPUT_DIRECTORY     = \"$tmp_dir/out\""
  echo "WARN_LOGFILE         = \"$tmp_dir/warnings.log\""
  echo "EXTRACT_ALL          = NO"
  echo "EXTRACT_PRIVATE      = $CHECK_PRIVATE"
  echo "WARN_IF_UNDOCUMENTED = YES"
  echo "WARN_IF_DOC_ERROR    = YES"
  # Some checks (e.g. wrong @param names) only run while generating an output, XML is the cheapest
  echo "GENERATE_HTML        = NO"
  echo "GENERATE_XML         = YES"
  echo "HAVE_DOT             = NO"
  echo "QUIET                = YES"
} | doxygen - >/dev/null

# Warnings, shown with repo-relative paths (the placeholders' own warnings are not the user's)
# Namespace members are reported twice (as namespace and file members): keep each warning once.
warnings="$(grep -vF "$placeholders" "$tmp_dir/warnings.log" | sed "s|$tmp_dir/src/||" |
  awk '!/warning:/ || !seen[$0]++' || true)"

if [[ -z "$warnings" ]]; then
  echo "C++ documentation OK (${#headers[@]} header(s) checked)."
  exit 0
fi

echo "C++ documentation is missing or wrong in changed headers:" >&2
echo "$warnings" | sed 's/^/  /' >&2
echo "" >&2
echo "Document them with Doxygen comments (see README, 'C++ documentation')." >&2

# In GitHub Actions, also annotate each problem on its line of the PR diff
if [[ "${GITHUB_ACTIONS:-}" == "true" ]]; then
  echo "$warnings" | sed -nE 's/^([^:]+):([0-9]+): warning: (.*)$/::error file=\1,line=\2::\3/p'
fi
exit 1
