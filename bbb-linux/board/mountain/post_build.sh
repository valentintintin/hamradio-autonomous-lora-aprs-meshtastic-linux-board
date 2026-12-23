#!/bin/sh
# $1 = TARGET_DIR. Sans clé SSH dans l'image, la carte serait inaccessible : on refuse de construire.
set -eu
TARGET="$1"
BOARD="$(dirname "$0")"

grep -q '^ssh-' "$BOARD/overlay/etc/ssh_authorized_keys" || { echo "post_build : mettre votre clé publique dans overlay/etc/ssh_authorized_keys" >&2; exit 1; }

mkdir -p "$TARGET/data"
mkdir -p "$BINARIES_DIR/extlinux"
cp "$BOARD/extlinux/extlinux.conf" "$BINARIES_DIR/extlinux/"

# /root reste un vrai dossier (la table de périphériques de Buildroot l'exige) : S01data y monte /data/root.
# Les clés d'hôte dropbear vivent aussi sur /data.
rm -rf "$TARGET/root" "$TARGET/etc/dropbear"
mkdir -m 700 "$TARGET/root"
ln -s /data/dropbear "$TARGET/etc/dropbear"

# Console série du port mini-USB (gadget CDC, ttyGS0) : maintenance au banc
sed -i '/ttyGS0/d' "$TARGET/etc/inittab"  # post_build tourne à chaque make : pas de doublon
echo 'ttyGS0::respawn:/usr/bin/gettygs' >> "$TARGET/etc/inittab"

# Démons inutiles ici : moins de processus, boot plus court
rm -f "$TARGET/etc/init.d/S01syslogd" "$TARGET/etc/init.d/S02klogd" "$TARGET/etc/init.d/S50crond" "$TARGET/etc/init.d/S41ifplugd"
