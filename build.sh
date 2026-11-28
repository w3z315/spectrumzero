#!/bin/sh
# Copy sources to the CardputerZero, build natively there, fetch the .deb into dist/.
set -eu
VERSION="${1:-0.1.0}"
HOST="${CPZ_HOST:-cpz}"
cd "$(dirname "$0")"
ssh "$HOST" 'mkdir -p ~/spectrumzero-build'
scp -q src/main.c src/radio.c src/radio.h src/png.c src/png.h src/font8.h packaging/spectrumzero.desktop \
    packaging/spectrumzero.png packaging/build-deb.sh "$HOST:spectrumzero-build/"
ssh "$HOST" "sh ~/spectrumzero-build/build-deb.sh $VERSION"
mkdir -p dist
scp -q "$HOST:spectrumzero-build/spectrumzero_${VERSION}_arm64.deb" dist/
echo "dist/spectrumzero_${VERSION}_arm64.deb"
