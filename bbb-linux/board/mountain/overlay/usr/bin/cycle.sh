#!/bin/sh
# Un cycle horaire : heure, télémétries, images, WebP vers la carte, rsync, poweroff.
# Chaque étape est bornée et son échec n'arrête pas les suivantes : ce qui manque est repris au cycle suivant
# (historique relu avec marge et dédoublonné par timestamp ; images supprimées seulement une fois envoyées).
. /etc/cycle.conf
[ -r /data/cycle.conf ] && . /data/cycle.conf
LOG=/data/cycle.log
IMG=/data/images
TMP=/tmp/cycle
SSH="ssh -o BatchMode=yes"  # bornée par rsync --timeout et timeout
mkdir -p $TMP

log() { echo "$(date '+%F %T') $*" >> $LOG; case $1 in FAIL*|timeout*) leds set 3 1 ;; esac; }
step() { name=$1; shift; if "$@"; then log "ok   $name"; else log "FAIL $name"; fi; }

# Garde-fou : quoi qu'il arrive on s'éteint avant le timeout de l'alimentation
( sleep $MAX_S; log "timeout $MAX_S s, arrêt forcé"; sync; poweroff -f ) &
GUARD=$!

# Journal borné (flash)
[ "$(wc -l < $LOG 2>/dev/null || echo 0)" -gt 500 ] && tail -n 200 $LOG > $TMP/log && cat $TMP/log > $LOG

# Le tableau de bord tient le port série : on le reprend pour la durée du cycle
killall dashboard 2>/dev/null && sleep 1

leds set 1 1
log "début, uptime $(cut -d. -f1 /proc/uptime) s"

# Heure du RTC de la carte (l'horloge de la BBB repart de 1970 à chaque mise sous tension)
STATUS=$(timeout 10 dashboard $PORT status)
if [ -n "$STATUS" ]; then
	set -- $STATUS
	EPOCH=$1; SOC=$2
	# < 2024 : RTC de la carte non réglé, on ne propage pas une date fausse
	if [ "$EPOCH" -gt 1704067200 ]; then date -s "@$EPOCH" >/dev/null && log "heure $(date +%T)"; fi
else
	log "FAIL status (carte muette)"
	SOC=-1
	# Carte absente : personne ne coupera l'alimentation, on reste allumé (nouvel essai au cycle suivant)
	NOCARD=1; kill $GUARD
fi

# Télémétries : tout ou rien, une seule transaction. Le .sql n'est utilisé que si dashboard a fini.
telemetry() {
	{
		echo "BEGIN;"
		echo "CREATE TABLE IF NOT EXISTS telemetry(ts INTEGER PRIMARY KEY, bat_mv INT, bat_ma INT, sol_mv INT, sol_ma INT, temp_in_c10 INT, hum_in INT, temp_out_c10 INT, hum_out INT, uptime_s INT);"
		timeout 30 dashboard $PORT history $HISTORY_N || return 1
		echo "COMMIT;"
	} > $TMP/t.sql || return 1
	sqlite3 $DB < $TMP/t.sql
}
step telemetry telemetry

# Réseau : la radio Wi-Fi peut démarrer après nous
LINK=0
host=${SERVER#*@}
for i in $(seq $LINK_WAIT_S); do
	if ping -c1 -W1 $host >/dev/null 2>&1; then LINK=1; break; fi
done
[ $LINK = 1 ] && { log "lien après ${i}s"; leds set 2 1; } || log "FAIL lien ($LINK_WAIT_S s)"

# Images : capture puis envoi ; --remove-source-files supprime seulement ce qui est arrivé
STAMP=$(date +%Y%m%d-%H%M%S)
n=0; FIRST=
for cam in $CAMERAS; do
	f=$IMG/$STAMP-$n.jpg; n=$((n+1))
	step "capture $cam" timeout 30 fswebcam -d $cam -S 10 -r $CAM_RES --jpeg 85 --no-banner $f
	[ -z "$FIRST" ] && [ -s $f ] && FIRST=$f
done
# Copie pour la page du BBB : rsync supprime les images envoyées
[ -n "$FIRST" ] && mkdir -p $LAST_PHOTOS && rm -f $LAST_PHOTOS/*.jpg && cp $IMG/$STAMP-*.jpg $LAST_PHOTOS/
[ $LINK = 1 ] && step rsync-images timeout 120 rsync -a --timeout=30 --remove-source-files -e "$SSH" $IMG/ $REMOTE_IMAGES

# Une image réduite pour la carte, qui la met en ROM pour émission radio
if [ -n "$FIRST" ]; then
	webp() { cwebp -quiet -q $WEBP_Q -resize $WEBP_SIZE $FIRST -o $TMP/i.webp; }
	step webp webp && step "img put" timeout 60 dashboard $PORT put $TMP/i.webp
fi

[ $LINK = 1 ] && step rsync-db timeout 120 rsync -a --timeout=30 -e "$SSH" $DB $REMOTE_DB

# Rester allumé tant que la batterie est pleine (hystérésis), sinon extinction
if [ "$SOC" -ge "$STAY_ON_HIGH" ]; then touch /data/stay_on; fi
if [ "$SOC" -ge 0 ] && [ "$SOC" -le "$STAY_ON_LOW" ]; then rm -f /data/stay_on; fi

# Le port est libre : page web disponible tant que la BBB reste allumée
/usr/bin/web.sh >/dev/null 2>&1 &

# Session SSH ouverte : on attend sa fin, au plus MAINT_MIN minutes. `ps | grep` car pgrep est absent.
waited=0
while [ "$(ps | grep -c '[d]ropbear')" -gt 1 ] && [ $waited -lt $((MAINT_MIN*60)) ]; do sleep 10; waited=$((waited+10)); done

sync
if [ -e /data/stay_on ] || [ -n "$NOCARD" ]; then
	log "reste allumé (batterie pleine ou carte absente)"
	# cycle suivant dans une heure, le garde-fou ci-dessus ne doit pas couper entre-temps
	kill $GUARD 2>/dev/null
	leds set 1 0
	sleep 3600
	exec /usr/bin/cycle.sh
fi
log "poweroff"
[ -e /data/noleds ] || sleep 10  # le temps de lire les LED (`leds off` supprime cette attente)
poweroff
