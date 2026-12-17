#!/bin/sh
# Copy this repo's code to the CardputerZero working copy (~/frametap) - the reverse of
# sync-from-pi.sh, for changes made on the PC side. Secrets (state/), logs/ and ref/ on the Pi
# are left alone.
#
# usage: scripts/push-to-pi.sh [ssh-host]   (default: cpz, an ~/.ssh/config alias for the CardputerZero)
set -eu
HOST=${1:-cpz}
cd "$(dirname "$0")/.."
tar cf - --exclude=__pycache__ app tools notes CLAUDE.md | ssh "$HOST" 'mkdir -p ~/frametap && cd ~/frametap && tar xf -'
echo "copied to $HOST:~/frametap"
