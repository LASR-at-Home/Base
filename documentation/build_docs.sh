#!/usr/bin/env bash
# Build API documentation for every ROS 2 package in this repository with rosdoc2.
#
# Usage:
#   documentation/build_docs.sh [OUTPUT_DIR]
#
# OUTPUT_DIR defaults to <repo root>/docs_output. Each package is rendered into
# OUTPUT_DIR/<package_name>/ and a top-level index.html links to all of them.
#
# Requirements: `pip install rosdoc2` (https://github.com/ros-infrastructure/rosdoc2).
# Sourcing a ROS 2 distro (e.g. /opt/ros/humble/setup.bash) beforehand lets autodoc
# import rclpy and friends; modules whose imports still fail are skipped by autodoc
# with a warning rather than failing the build.
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$(mkdir -p "${1:-$REPO_ROOT/docs_output}" && cd "${1:-$REPO_ROOT/docs_output}" && pwd)"

# pip --user installs put `rosdoc2` and the Sphinx tools it calls into ~/.local/bin,
# which is not always on PATH (e.g. inside the Apptainer container). Add it if needed.
if ! command -v rosdoc2 >/dev/null 2>&1; then
    USER_BIN="$(python3 -m site --user-base 2>/dev/null)/bin"
    [ -d "$USER_BIN" ] && export PATH="$USER_BIN:$PATH"
fi
if ! command -v rosdoc2 >/dev/null 2>&1; then
    echo "rosdoc2 not found. Install it with: python3 -m pip install rosdoc2" >&2
    exit 1
fi

WORK="$OUT/.work"
CROSS="$OUT/.cross"
HTML="$OUT"
mkdir -p "$WORK" "$CROSS"

packages=()
failed=()

while IFS= read -r package_xml; do
    package_dir="$(dirname "$package_xml")"
    name="$(sed -n 's#.*<name>\(.*\)</name>.*#\1#p' "$package_xml" | head -n 1)"
    echo "=== rosdoc2: $name ($package_dir)"
    if (cd "$WORK" && rosdoc2 build \
            --package-path "$package_dir" \
            --doc-build-directory "$WORK" \
            --cross-reference-directory "$CROSS" \
            --output-directory "$HTML"); then
        packages+=("$name")
    else
        failed+=("$name")
    fi
done < <(find "$REPO_ROOT" -name package.xml \
            -not -path '*/.git/*' -not -path '*/node_modules/*' \
            -not -path '*/build/*' -not -path '*/install/*' \
            -not -path "$OUT/*" | sort)

# Top-level landing page linking every package's documentation.
{
    echo '<!DOCTYPE html><html><head><meta charset="utf-8"><title>LASR Base documentation</title></head><body>'
    echo '<h1>LASR Base documentation</h1><ul>'
    for name in $(printf '%s\n' "${packages[@]}" | sort); do
        echo "<li><a href=\"$name/index.html\">$name</a></li>"
    done
    echo '</ul></body></html>'
} > "$HTML/index.html"

rm -rf "$WORK" "$CROSS"

echo "Built documentation for ${#packages[@]} package(s) into $HTML"
if [ "${#failed[@]}" -gt 0 ]; then
    echo "Failed: ${failed[*]}" >&2
    exit 1
fi
