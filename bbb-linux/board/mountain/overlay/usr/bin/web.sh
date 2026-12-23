#!/bin/sh
# Tableau de bord de la BBB. Réglages : /etc/cycle.conf, surchargeables par /data/cycle.conf.
. /etc/cycle.conf
[ -r /data/cycle.conf ] && . /data/cycle.conf
exec dashboard serve -p $PORT -l $WEB_LISTEN -w /usr/share/dashboard -d $DB -m $LAST_PHOTOS
