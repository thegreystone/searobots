#!/usr/bin/env bash
# Adds SeaRobots to the application menu for the current user, with its name and icon.
# Run it from the unpacked bundle; run it again after moving the folder.
# To remove: rm "${XDG_DATA_HOME:-$HOME/.local/share}/applications/searobots-viewer.desktop"
set -euo pipefail

dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "$dir" in
*[\"\`\$\\\|\&%]* | *$'\n'*)
	echo "Move the SeaRobots folder to a path without \" \` \$ \\ | & % or newlines, then run this again." >&2
	exit 1
	;;
esac

data_home="${XDG_DATA_HOME:-}"
[[ "$data_home" == /* ]] || data_home="$HOME/.local/share"
apps="$data_home/applications"
mkdir -p "$apps"

sed -e "s|^Exec=.*|Exec=\"$dir/searobots-viewer\" %f|" \
	-e "s|^Icon=.*|Icon=$dir/searobots-viewer.png|" \
	"$dir/searobots-viewer.desktop" >"$apps/searobots-viewer.desktop"
echo "Installed $apps/searobots-viewer.desktop"
