#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Refresh the copied decoder sources in decoder/ from an icap-sdk checkout:
#   tools/sync-decoder.sh ../icap-sdk
# q65beacon/src and the mfsk-core patch come from icap-sdk; mfsk-core itself is fetched from
# crates.io (checksum-pinned, as icap-sdk's build_decoder.sh does) and patched.
# Needs curl, tar, patch, sha256sum, rsync.  Review with `git diff` and run hostcheck before committing.
set -e
[ $# -eq 1 ] || { echo "usage: $0 <icap-sdk checkout>" >&2; exit 2; }
SDK=$(cd "$1" && pwd)
SRC=$SDK/apps/q65/decoder
[ -f "$SRC/q65beacon/src/lib.rs" ] || { echo "$SRC/q65beacon/src/lib.rs not found" >&2; exit 1; }
cd "$(dirname "$0")/.."
V=0.10.1
SUM=84326ff4728ae29c4af37065106dd1d6d754791560eaa2d0669aa8ff7c1a25e3
TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT

rsync -a --delete --exclude bin "$SRC/q65beacon/src/" decoder/q65beacon/src/
cp "$SRC/mfsk-core-$V-icap.patch" decoder/

curl -sSfL -o "$TMP/m.crate" "https://static.crates.io/crates/mfsk-core/mfsk-core-$V.crate"
echo "$SUM  $TMP/m.crate" | sha256sum -c -
tar -xzf "$TMP/m.crate" -C "$TMP"
(cd "$TMP/mfsk-core-$V" && patch -s -p1 < "$OLDPWD/decoder/mfsk-core-$V-icap.patch")
rsync -a --delete "$TMP/mfsk-core-$V/src/" decoder/mfsk-core/src/
cp "$TMP/mfsk-core-$V/Cargo.toml" "$TMP/mfsk-core-$V/README.md" decoder/mfsk-core/

C=$(git -C "$SDK" rev-parse --short HEAD 2>/dev/null || echo unknown)
sed -i "s/of icap-sdk at commit \`[^\`]*\`/of icap-sdk at commit \`$C\`/" decoder/README.md
echo "decoder/ refreshed from icap-sdk $C"
