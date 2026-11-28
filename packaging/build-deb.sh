#!/bin/sh
# Runs ON the CardputerZero (native arm64 gcc): compile and pack spectrumzero_<ver>_arm64.deb.
set -eu
VERSION="${1:-0.1.0}"
cd "$(dirname "$0")"
gcc -O2 -Wall -Wextra -o spectrumzero main.c radio.c png.c -lm -lpthread
strip spectrumzero
root=pkgroot
rm -rf "$root"
install -Dm755 spectrumzero "$root/usr/share/APPLaunch/bin/spectrumzero"
install -Dm644 spectrumzero.desktop "$root/usr/share/APPLaunch/applications/spectrumzero.desktop"
install -Dm644 spectrumzero.png "$root/usr/share/APPLaunch/share/images/spectrumzero.png"
mkdir -p "$root/DEBIAN"
cat > "$root/DEBIAN/control" <<CTRL
Package: spectrumzero
Version: $VERSION
Section: hamradio
Priority: optional
Architecture: arm64
Depends: libc6, pipewire-bin
Maintainer: w3z315 <w3z315@users.noreply.github.com>
Installed-Size: $(du -sk "$root/usr" | cut -f1)
Description: Spectrum analyser and waterfall for the CardputerZero
 Audio spectrum of the built-in microphone, or a receive-only RSSI sweep
 with the LoRa-1262 cap (SX1262, 850-930 MHz) or the CC1101 cap
 (300-348, 387-464 and 779-928 MHz). Shows what is sending nearby.
Homepage: https://github.com/w3z315/spectrumzero
CTRL
dpkg-deb --root-owner-group --build "$root" "spectrumzero_${VERSION}_arm64.deb"
