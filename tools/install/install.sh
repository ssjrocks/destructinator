#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Installs a release archive (Destructinator-<version>-linux-x86_64.tar.gz, from the releases page or
# build/release/) for this user: the game in ~/.local/opt/destructinator, a launcher in the app menu and one on
# the desktop. An install there already is replaced, except its Saved folder (settings, logs, the reporter's id).
#   tools/install/install.sh ARCHIVE
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
archive=${1:?usage: install.sh Destructinator-<version>-linux-x86_64.tar.gz}
[[ -f $archive ]] || { echo "install.sh: no file $archive" >&2; exit 1; }
dest=$HOME/.local/opt/destructinator
apps=$HOME/.local/share/applications
icons=$HOME/.local/share/icons/hicolor/scalable/apps
desk=$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")

tmp=$(mktemp -d "$HOME/.local/opt/.destructinator-install.XXXXXX" 2>/dev/null || { mkdir -p "$HOME/.local/opt"; mktemp -d "$HOME/.local/opt/.destructinator-install.XXXXXX"; })
trap 'rm -rf "$tmp"' EXIT
tar -C "$tmp" -xzf "$archive"
top=$(find "$tmp" -mindepth 1 -maxdepth 1 -type d | head -1)
[[ -x $top/Destructinator.sh ]] || { echo "install.sh: $archive has no Destructinator.sh at its top" >&2; exit 1; }
mkdir -p "$dest"
rsync -a --delete --exclude='/Destructinator/Saved/' "$top"/ "$dest"/

mkdir -p "$apps" "$icons"
cp "$here/destructinator.svg" "$icons/destructinator.svg"
entry() {
    cat <<EOF
[Desktop Entry]
Type=Application
Name=Destructinator
Comment=Destruction sandbox: buildings simulated beam by beam
Exec=$dest/Destructinator.sh
Path=$dest
Icon=destructinator
Terminal=false
Categories=Game;Simulation;
Keywords=destruction;physics;sandbox;demolition;
EOF
}
entry > "$apps/destructinator.desktop"
update-desktop-database "$apps" 2>/dev/null || true
if [[ -d $desk ]]; then
    entry > "$desk/destructinator.desktop"
    chmod +x "$desk/destructinator.desktop"
    gio set "$desk/destructinator.desktop" metadata::trusted true 2>/dev/null || true
fi
echo "install.sh: $(basename "$top") in $dest; launchers: $apps/destructinator.desktop${desk:+, $desk/destructinator.desktop}"
