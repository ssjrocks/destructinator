#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#
# Publishes the packaged game (tools/package.sh) as a GitHub pre-release v<version>, the version being
# Config/DefaultGame.ini's ProjectVersion. Release notes: docs/releases/<version>.md.
# Refuses when the tree is dirty or not pushed, the tag exists, or the package has no report server compiled in
# (--no-reports skips that check). Archive and checksums go to build/release/.
#   tools/release.sh [--no-reports] [--dry-run]
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
cd "$root"
need_reports=1 dry=0
for a in "$@"; do
    case $a in
        --no-reports) need_reports=0 ;;
        --dry-run) dry=1 ;;
        *) echo "release.sh: unknown option $a" >&2; exit 2 ;;
    esac
done
version=$(sed -nE 's/^ProjectVersion=([0-9][0-9A-Za-z.-]*)\s*$/\1/p' Config/DefaultGame.ini | head -1)
[[ -n $version ]] || { echo "release.sh: no ProjectVersion in Config/DefaultGame.ini" >&2; exit 1; }
tag=v$version
notes=docs/releases/$version.md
pkg=build/package/Linux
bin=$pkg/Destructinator/Binaries/Linux/Destructinator
[[ -f $notes ]] || { echo "release.sh: write $notes first" >&2; exit 1; }
[[ -x $bin ]] || { echo "release.sh: no packaged game at $bin (run tools/package.sh)" >&2; exit 1; }
if [[ -n $(git status --porcelain) ]]; then echo "release.sh: the tree has uncommitted changes" >&2; exit 1; fi
git fetch -q origin
[[ $(git rev-parse HEAD) == $(git rev-parse origin/main) ]] || { echo "release.sh: HEAD is not pushed to origin/main" >&2; exit 1; }
if gh release view "$tag" >/dev/null 2>&1 || git rev-parse -q --verify "refs/tags/$tag" >/dev/null; then
    echo "release.sh: $tag exists already" >&2; exit 1
fi
if (( need_reports )); then
    host=$(sed -nE "s#^APP_REPORTS_URL=[\"']?https://([^/\"']+).*#\1#p" "$HOME/dev/app-reports/config.local" | head -1)
    [[ -n $host ]] && grep -aqF "$host" "$bin" || { echo "release.sh: the package has no report server compiled in" >&2; exit 1; }
fi

name=Destructinator-$version-linux-x86_64
out=build/release
rm -rf "$out/$name" "$out/$name.tar.gz"
mkdir -p "$out/$name"
# Everything but the full debug info (*.debug, kept in build/package for addr2line); the .sym files stay, they
# let Unreal name the functions in a crash's call stack.
rsync -a --exclude='*.debug' --exclude='Manifest_DebugFiles_*' "$pkg"/ "$out/$name/"
cp LICENSE LICENSE-EXCEPTION.md THIRD_PARTY_NOTICES.md README.md "$out/$name/"
tar -C "$out" -czf "$out/$name.tar.gz" "$name"
rm -rf "${out:?}/$name"
(cd "$out" && sha256sum "$name.tar.gz" > "$name.sha256")
ls -la "$out/$name.tar.gz"
(( dry )) && { echo "release.sh: dry run, nothing published"; exit 0; }
gh release create "$tag" --prerelease --target "$(git rev-parse HEAD)" --title "Destructinator $version" \
    --notes-file "$notes" "$out/$name.tar.gz" "$out/$name.sha256"
