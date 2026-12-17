#!/bin/sh
# Pull the working copy from CardputerZero into this repo (PC side).
# The Pi has too little RAM for git work, so the Pi stays the place where code is edited
# and this repo is updated from it. Secrets (state/), logs/ and ref/ are never copied.
#
# usage: scripts/sync-from-pi.sh [ssh-host]   (default: cpz, an ~/.ssh/config alias for the CardputerZero)
set -eu
HOST=${1:-cpz}
cd "$(dirname "$0")/.."
ssh "$HOST" 'cd ~/frametap && tar cf - --exclude=__pycache__ app tools notes CLAUDE.md' | tar xf -
git status --short
