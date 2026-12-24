# Tableau de bord du répéteur

Un seul programme C, le même sur le serveur maison et sur le BeagleBone : serveur web devant le port USB de la
carte, et commandes utilisées par `cycle.sh`. Page : télémétrie, commandes, relais, courbes, photos, export CSV,
envoi d'image (converti en WebP par le navigateur) et OTA.

| Fichier | Rôle |
|---|---|
| `board.c` | Port série et protocole de la carte (réponses, envois de fichiers, dumps binaires) |
| `web.c` | API HTTP (civetweb, cJSON, SQLite) |
| `main.c` | Ligne de commande |
| `www/index.html` | La page |

## Compiler

```sh
sudo apt install gcc make libcivetweb-dev libcjson-dev libsqlite3-dev
make
python3 test.py     # sur PC, avec une fausse carte
```
Pour le BeagleBone, c'est `bbb-linux/` qui compile (paquet Buildroot `dashboard`).

## Utiliser

```sh
./dashboard serve -p /dev/serial/by-id/usb-...      # http://127.0.0.1:8080
./dashboard /dev/ttyACM0 status                     # aussi : history N, csv history|eventlog [N], put image.webp, get image.webp
```

| Option de `serve` | Défaut | |
|---|---|---|
| `-p PORT` | aucun | sans port : courbes et photos seulement |
| `-l IP:PORT` | `127.0.0.1:8080` | `0.0.0.0:8080` ouvre au réseau, **sans mot de passe** |
| `-w DOSSIER` | `www` | la page |
| `-d BASE` | `telemetry.db` | base remplie par `cycle.sh` |
| `-m DOSSIER` | `photos` | images `.jpg` |
| `-i S` | 30 | période de la commande `json` (0 : jamais) |

Un seul programme à la fois sur le port (verrou `flock`).

## À la maison

Le serveur lit ce que le BeagleBone envoie déjà par `rsync` :

```sh
./dashboard serve -w www -d /home/valentin/Data/telemetry/telemetry.db -m /home/valentin/Data/cameras/bbb
```

Le serveur web de la maison relaie la page, et `bbb/` vers le BeagleBone. Quand le BeagleBone répond et tient la
carte, la page s'en sert en direct ; sinon elle montre les courbes et les photos. nginx :

```nginx
location /repeteur/ {
    auth_basic "repeteur"; auth_basic_user_file /etc/nginx/repeteur.htpasswd;
    proxy_pass http://127.0.0.1:8080/;
}
location /repeteur/bbb/ {
    auth_basic "repeteur"; auth_basic_user_file /etc/nginx/repeteur.htpasswd;
    client_max_body_size 2m;        # firmware OTA
    proxy_connect_timeout 2s;       # BeagleBone éteint
    proxy_read_timeout 200s;        # envoi OTA
    proxy_pass http://192.168.1.10:8080/;
}
```
Apache (`proxy`, `proxy_http`), dans cet ordre, avec la même protection par mot de passe :
```apache
ProxyPass /repeteur/bbb/ http://192.168.1.10:8080/ connectiontimeout=2 timeout=200
ProxyPass /repeteur/     http://127.0.0.1:8080/
```
Garder le `/` final de `/repeteur/` dans l'adresse.

## Secours : le port de la carte à la maison (à la place de VirtualHere)

Par SSH, sans logiciel propriétaire ni port ouvert en plus :
```sh
socat PTY,link=/tmp/carte,raw,echo=0 EXEC:"ssh root@192.168.1.10 tunnel.sh"
./dashboard serve -p /tmp/carte          # dans un autre terminal
```
`tunnel.sh` arrête le tableau de bord du BeagleBone et prend le port ; le cycle suivant le signale « carte muette »
tant que le tunnel est ouvert. Ce n'est que le port série : pas de `picotool` à distance.

Pour partager le vrai périphérique USB (`dfu` puis `picotool` depuis la maison), l'équivalent libre de VirtualHere
est **USB/IP**, inclus dans le noyau Linux ; l'image du BeagleBone n'est pas préparée pour.

## API

| Requête | Effet |
|---|---|
| `GET api/telemetry` | `{connected, age_s, data}`, `data` = dernière réponse à `json` |
| `GET api/lines?after=N` | `{next, lines}` : console (6000 dernières lignes, 255 octets max chacune) |
| `GET api/history?hours=H` | `{bucket_s, rows}` : moyennes tirées de la base, sur les H dernières heures connues |
| `GET api/photos`, `photos/<nom>` | les 24 dernières images |
| `GET api/csv?kind=history` ou `eventlog` | dump complet lu sur la carte |
| `POST api/cmd` | corps = une commande ; `{ok, after}`, la réponse se lit avec `lines?after=` |
| `POST api/upload?cmd=ota`, `img+put` | corps = le fichier ; `ok` dit si la carte a accepté |

Les `POST` exigent l'en-tête `X-Dashboard: 1` :
`curl -H 'X-Dashboard: 1' --data-binary 'version' http://127.0.0.1:8080/api/cmd`
