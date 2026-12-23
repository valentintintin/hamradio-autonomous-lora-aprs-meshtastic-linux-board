# BeagleBone Black du répéteur : image Buildroot et cycle horaire

La BBB n'est allumée que le temps d'un cycle (~1 min), puis `poweroff`. Elle parle à la carte RP2040 par le
**port USB (CDC, `/dev/ttyACM0`)** : le CLI `img put` / `history dump` n'est accepté que là (`isLocal`).

## Cycle (`board/mountain/overlay/usr/bin/cycle.sh`)
`dashboard` (`../dashboard`) fait tout ce dialogue : en ligne de commande pendant le cycle, puis en serveur web
(`http://192.168.1.253:8080`, sans mot de passe) tant que la BBB reste allumée. Il est arrêté au début de chaque cycle.

1. `dashboard <port> status` : heure du RTC de la carte (`"rtc"` du `json`) → `date -s`. Ignorée si < 2024.
2. `dashboard <port> history 36` : 36 derniers records (5 min chacun) → SQL → **une transaction** SQLite
   (`/data/telemetry.db`, clé = timestamp : les doublons sont ignorés, un cycle manqué est rattrapé).
3. Attente du lien (`LINK_WAIT_S`), capture `fswebcam`, `rsync --remove-source-files` des images.
4. JPEG → WebP (`cwebp`) → `dashboard <port> put` (= `img put`, image en ROM de la carte, 128 Ko max).
5. `rsync` de la base. 6. `sync`, `poweroff`.

Une étape qui échoue est journalisée (`/data/cycle.log`, borné à 500 lignes) et n'arrête pas les suivantes.
Garde-fou : `MAX_S` (240 s) force l'arrêt, sous le timeout de 5 min de l'alimentation.
Réglages dans `/etc/cycle.conf`, surchargeables par `/data/cycle.conf` sans reflasher.

Maintenance : `touch /data/nocycle` (la BBB reste allumée) ; une session SSH ouverte en fin de cycle est attendue
`MAINT_MIN` minutes ; batterie pleine (SOC Victron ≥ 80 %, jusqu'à ≤ 60 %) : reste allumée.

## Construire
```sh
# 1. votre clé publique (~/.ssh/id_rsa.pub) est déjà dans board/mountain/overlay/etc/ssh_authorized_keys ;
#    `ssh root@192.168.1.253`. Le build refuse sans clé (sinon la carte serait inaccessible).
# 2. adapter l'IP, SERVER, les chemins distants (overlay/etc/network/interfaces, overlay/etc/cycle.conf)
git clone https://gitlab.com/buildroot.org/buildroot.git -b 2026.08.3 && cd buildroot   # ou le tarball
make BR2_EXTERNAL=<dépôt>/bbb-linux mountain_bbb_defconfig
make                      # -> output/images/emmc.img (boot FAT 16 Mo, rootfs squashfs, /data ext4 1 Go)
```
Le defconfig se construit de bout en bout avec Buildroot 2026.08.3 (build complet fait, options kernel du fragment
vérifiées dans le `.config`). **L'image n'a pas été démarrée sur une carte.**

## Flasher l'eMMC
**Essai sans toucher à l'eMMC** : `dd` la même image sur une SD (≥ 1,2 Go), S2 maintenu au branchement : la BBB démarre sur la SD
(`/data` est alors la partition 3 de la SD). Sinon, flasher l'eMMC : démarrer la BBB sur une SD Debian (bouton S2 maintenu), copier `emmc.img`, puis :
`dd if=emmc.img of=/dev/mmcblk1 bs=1M conv=fsync` (l'eMMC est `mmcblk1` quand on boote sur SD : vérifier avec `lsblk`).
Retirer la SD, redémarrer.

## LED et mini-USB (au banc)
- LED USR0..3 : **0** Linux démarré et `/data` monté · **1** cycle en cours · **2** lien vers le serveur trouvé ·
  **3** au moins une étape a échoué (ou `/data` non monté). Aucune LED = le kernel n'a pas fini de démarrer.
  `leds off` les coupe pour de bon (crée `/data/noleds`, supprime aussi l'attente de 10 s avant `poweroff`), `leds on` les rend.
- Carte RP2040 absente ou muette : la BBB **reste allumée** et réessaie toute l'heure (personne ne la couperait).
- Le détail d'un cycle est dans `/data/cycle.log` : BBB éteinte, monter la partition 3 de la SD sur le PC pour le lire.
- Mini-USB = gadget CDC : un port série (`/dev/ttyACM*` côté PC, 115200, login `root` sans mot de passe) et une carte réseau
  (BBB `192.168.7.2/30`, donner `192.168.7.1/30` au PC puis `ssh root@192.168.7.2`).

## À vérifier au premier démarrage (console série 115200, ttyS0)
- `dmesg` montre `ttyACM0` (carte RP2040 branchée), `eth0` (lien), `/dev/video0` (webcam) : sinon un pilote manque
  au fragment `linux.fragment` (tout est en dur, `# CONFIG_MODULES is not set`) → `make linux-menuconfig`.
- U-Boot lit `extlinux/extlinux.conf` (distro_bootcmd : SD puis eMMC) : sinon `boot` au prompt, `ls mmc 1:1 /`.
- I2C : `i2cdetect -l` liste les bus (`/dev/i2c-N`). LEDs : `leds on` / `leds off` (sysfs, éteintes au boot).
- `mount` : `/` en `ro` (squashfs), `/data` en `rw`. `dashboard /dev/ttyACM0 status` répond (après `killall dashboard`).
- Clé SSH client pour le serveur : `ssh-keygen`-équivalent dropbear `dropbearkey -t ed25519 -f /root/.ssh/id_dropbear`,
  ajouter la clé publique au serveur, puis un premier `ssh serveur` pour remplir `known_hosts` (stocké sur `/data`).
- Si `date -s @epoch` n'est pas accepté par le BusyBox : le journal affichera `heure` absent.

## Temps de démarrage
Le journal donne l'uptime au début du cycle (`début, uptime N s`). Pour détailler : console série sans `quiet`
(retirer `quiet loglevel=0` de `extlinux.conf`) et `printk.time`. Leviers dans l'ordre : `BOOTDELAY=0` (fait), kernel
sans modules (fait), squashfs LZ4 (fait), puis **Falcon** ci-dessous.

### Falcon (phase 2, non fait, non vérifié)
Le SPL charge directement le kernel et saute U-Boot (~1 s de moins). Principe (`doc/README.falcon` d'U-Boot) :
kernel en `uImage` (`BR2_LINUX_KERNEL_UIMAGE=y`), U-Boot (`CONFIG_SPL_OS_BOOT=y` est déjà dans `am335x_evm`, constaté au build), puis une fois au prompt
U-Boot : `spl export fdt` après avoir chargé kernel et DTB, et écrire le fichier `args` dans la partition FAT.
Si `args` ou `uImage` manquent, le SPL retombe sur U-Boot : on ne perd pas la carte, mais le tester sur le banc
avant de l'envoyer en montagne.

## Mesure de consommation
Alimenter la BBB en 5 V à travers un wattmètre USB ou un shunt + oscilloscope/INA (même chaîne que l'INA3221 de
la carte, canal libre). Relever : (a) BBB éteinte par `poweroff` mais 5 V présent (veille PMIC), (b) pic au boot,
(c) moyenne pendant le cycle, (d) durée totale (`cycle.log`). Énergie par jour = 24 × (E_cycle) + (24 h − 24 × t_cycle) × P_veille ;
comparer à la production solaire hivernale. Refaire la mesure avec la radio Wi-Fi alimentée par le même 5 V.

## Pas fait ici (dépend de décisions ouvertes)
- **Alimentation** : sans MCU dédié, c'est le RP2040 qui doit allumer la BBB toutes les heures (relais/load switch
  à désigner), la couper après 5 min, gérer le mode maintenance de 30 min. C'est du firmware, à décider avant.
  Réflexion et liste des tâches (watchdog côté carte) : `../rp2040-lora-aprs/TESTS_CARTE.md`, « Reste à faire ».
- Caméra Reolink (déchargement de sa carte SD par API) : repoussé à plus tard.
- `dashboard` / `cycle.sh` ne sont pas testés sur la vraie carte. `dashboard` l'est contre une fausse carte
  (`python3 ../dashboard/test.py`).
