#!/bin/sh
# Prête le port série de la carte à un autre PC, par SSH (voir dashboard/README.md).
# flock-ex-nb : le cycle horaire et le tableau de bord ne peuvent pas lire en même temps.
killall dashboard 2>/dev/null && sleep 1
exec socat - ${1:-/dev/ttyACM0},raw,echo=0,flock-ex-nb
