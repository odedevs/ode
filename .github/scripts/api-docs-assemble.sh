#!/usr/bin/env bash
#
# Turn a folder of per-version API references into the published site.
#
# Usage: api-docs-assemble.sh <site-dir>
#
# <site-dir> holds one folder per version, as written by api-docs-build.sh
# (0.16.6/, master/, ...). This adds latest/, a copy of the newest release,
# and an index.html that links to every version.

set -euo pipefail

if [ $# -ne 1 ]; then
	echo "Usage: $0 <site-dir>" >&2
	exit 2
fi

cd "$1"

release='^[0-9]+\.[0-9]+(\.[0-9]+)?$'
folders=$(find . -mindepth 1 -maxdepth 1 -type d ! -name latest -printf '%f\n')
releases=$(grep -E "$release" <<< "$folders" | sort -Vr || true)
branches=$(grep -Ev "$release" <<< "$folders" | sort || true)
latest=$(head -n 1 <<< "$releases")

if [ -z "$latest$branches" ]; then
	echo "No version folder in $1" >&2
	exit 1
fi

rm -rf latest
if [ -n "$latest" ]; then
	cp -r "$latest" latest
fi

item() {
	echo "<li><a href=\"$1/index.html\">$2</a></li>"
}

{
	cat <<-'EOF'
	<!DOCTYPE html>
	<html lang="en">
	<head>
	<meta charset="utf-8">
	<meta name="viewport" content="width=device-width, initial-scale=1">
	<title>ODE API reference</title>
	<style>
	body { font-family: sans-serif; max-width: 40em; margin: 2em auto; padding: 0 1em; line-height: 1.5; }
	h2 { font-size: 1.1em; margin-top: 1.5em; }
	</style>
	</head>
	<body>
	<h1>Open Dynamics Engine API reference</h1>
	EOF
	if [ -n "$latest" ]; then
		echo "<p><a href=\"latest/index.html\">Latest release ($latest)</a></p>"
	fi
	if [ -n "$branches" ]; then
		echo "<h2>In development</h2>"
		echo "<ul>"
		while read -r name; do item "$name" "$name"; done <<< "$branches"
		echo "</ul>"
	fi
	if [ -n "$releases" ]; then
		echo "<h2>Releases</h2>"
		echo "<ul>"
		while read -r name; do item "$name" "$name"; done <<< "$releases"
		echo "</ul>"
	fi
	cat <<-'EOF'
	<p><a href="https://github.com/odedevs/ode">ODE on GitHub</a></p>
	</body>
	</html>
	EOF
} > index.html

echo "Site assembled: latest = ${latest:-none}"
