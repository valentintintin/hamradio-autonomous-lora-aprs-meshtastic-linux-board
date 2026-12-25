#!/bin/bash
# Vérification avant commit : tous les tests, le firmware (slot 0) et le simulateur, en parallèle.
#   ./verifier.sh                    tout
#   ./verifier.sh test_cli_commands  seulement ce test
# Le slot 1 a le même code, lié à une autre adresse : le compiler seulement pour préparer une mise à jour `ota`.
cd "$(dirname "$0")" || exit 1
B=$PWD/.pio/verifier  # un dossier de build par travail : PlatformIO les viderait l'un sous l'autre
LOTS=6
mkdir -p "$B" && rm -f "$B"/*.log

if [ $# -gt 0 ]; then
  PLATFORMIO_BUILD_DIR=$B/tests exec pio test -e native_test "${@/#/-f}"
fi

# Chaque lot voit sa copie du build des tests sous le même chemin (montage privé) : rien n'est recompilé.
lot() {
  mkdir -p "$B/lot$1" && rsync -a --delete "$B/tests/" "$B/lot$1/" || return 1
  local filters=() i=0 t
  for t in $(ls -S test/*/test_main.cpp); do  # les plus gros d'abord, répartis à tour de rôle
    [ $((i++ % LOTS)) -eq "$1" ] && filters+=(-f "$(basename "$(dirname "$t")")")
  done
  PLATFORMIO_BUILD_DIR=$B/tests unshare -rm sh -c 'mount --bind "$1" "$2" && shift 2 && exec "$@"' \
    sh "$B/lot$1" "$B/tests" pio test -e native_test "${filters[@]}" >"$B/lot$1.log" 2>&1
}

tests() {
  PLATFORMIO_RUN_JOBS=4 PLATFORMIO_BUILD_DIR=$B/tests \
    pio test -e native_test -f test_aprs_dedup --without-testing >"$B/tests.log" 2>&1 || return 1
  local pids=() k p rc=0
  for ((k = 0; k < LOTS; k++)); do lot $k & pids+=($!); done
  for p in "${pids[@]}"; do wait "$p" || rc=1; done
  return $rc
}

build() {  # $1 : env PlatformIO
  PLATFORMIO_BUILD_DIR=$B/$1 pio run -j 2 -e "$1" >"$B/$1.log" 2>&1
}

run() {  # $1 : nom affiché, puis la commande
  local name=$1; shift
  if "$@"; then echo "OK     $name ($SECONDS s)"; else echo "ÉCHEC  $name ($SECONDS s)"; return 1; fi
}

rc=0
run tests tests & pids=($!)
run firmware build rp2040_lora_dual & pids+=($!)
run simulateur build native & pids+=($!)
for p in "${pids[@]}"; do wait "$p" || rc=1; done
grep -hE '\[FAILED\]|\[ERRORED\]|error:' "$B"/*.log
grep -hoE '[0-9]+ succeeded' "$B"/lot*.log | awk '{s += $1} END {print s + 0 " tests réussis"}'
[ $rc -eq 0 ] || echo "Détails : $B/*.log"
exit $rc
