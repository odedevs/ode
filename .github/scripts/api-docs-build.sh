#!/usr/bin/env bash
#
# Build the Doxygen API reference of one ODE version.
#
# Usage: api-docs-build.sh <git-ref> <output-dir> [<label>]
#
# Run from the root of an ODE checkout. The Doxygen configuration
# (ode/doc/Doxyfile.in), the main page (ode/doc/main.dox) and the logo come
# from that checkout; the public headers come from <git-ref>. This lets every
# released version be documented with the same, current, configuration.
#
# <label> is shown as the project number on every page; it defaults to
# <git-ref>. The HTML is written to <output-dir>, which must not exist yet.

set -euo pipefail

if [ $# -lt 2 ] || [ $# -gt 3 ]; then
	echo "Usage: $0 <git-ref> <output-dir> [<label>]" >&2
	exit 2
fi

ref=$1
out=$2
label=${3:-$1}
src=$(pwd)

if [ -e "$out" ]; then
	echo "$out already exists" >&2
	exit 1
fi

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

# The headers of the requested version, and its CMakeLists.txt for the version
# numbers.
git archive "$ref" include/ode CMakeLists.txt | tar -x -C "$work"

cmake_version() {
	tr -d '\r' < "$work/CMakeLists.txt" | sed -n "s/^set(VERSION_$1 \([0-9]*\))\$/\1/p"
}
major=$(cmake_version MAJOR)
minor=$(cmake_version MINOR)
patch=$(cmake_version PATCH)
if [ -z "$major" ] || [ -z "$minor" ] || [ -z "$patch" ]; then
	echo "Cannot read the version numbers from $ref:CMakeLists.txt" >&2
	exit 1
fi

# precision.h and version.h are generated at configure time. Generate them the
# way a default CMake configuration would (single precision).
for header in precision version; do
	sed \
		-e "s/@ODE_PRECISION@/dSINGLE/" \
		-e "s/@ODE_VERSION@/$major.$minor.$patch/" \
		-e "s/@ODE_VERSION_MAJOR@/$major/" \
		-e "s/@ODE_VERSION_MINOR@/$minor/" \
		-e "s/@ODE_VERSION_PATCH@/$patch/" \
		"$work/include/ode/$header.h.in" > "$work/include/ode/$header.h"
done

# Paths written into the configuration below are not converted by MSYS2 or
# Cygwin, so give a native doxygen.exe Windows paths there.
native_path() {
	if command -v cygpath > /dev/null; then
		cygpath -m "$1"
	else
		echo "$1"
	fi
}

# Doxygen reads its configuration from stdin with "-", and a later setting
# overrides an earlier one: append the values of the @...@ placeholders and
# the output location to the template. Run it from the work folder so that the
# file paths shown in the docs start at include/ode.
mkdir -p "$work/out"
{
	cat "$src/ode/doc/Doxyfile.in"
	echo "PROJECT_NUMBER   = \"$label\""
	echo "PROJECT_LOGO     = \"$(native_path "$src/web/ODElogo.png")\""
	echo "INPUT            = \"$(native_path "$work/include/ode")\" \"$(native_path "$src/ode/doc/main.dox")\""
	echo "OUTPUT_DIRECTORY = \"$(native_path "$work/out")\""
	echo "HTML_OUTPUT      = html"
	echo "QUIET            = YES"
} | (cd "$work" && doxygen -)

mkdir -p "$(dirname "$out")"
mv "$work/out/html" "$out"
echo "API reference of $ref written to $out"
