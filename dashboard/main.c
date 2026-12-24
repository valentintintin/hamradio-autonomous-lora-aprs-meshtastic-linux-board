/* dashboard serve [options]                      serveur web
 * dashboard <port> status                        "<epoch RTC> <SOC Victron %>" (SOC = -1 si absent)
 * dashboard <port> history <N>                   N derniers records, en SQL (clé = timestamp)
 * dashboard <port> csv history|eventlog [N]      dump en CSV
 * dashboard <port> put <fichier>                 `img put` : image mise en ROM de la carte
 * dashboard <port> get <fichier>                 `img get` : image en ROM de la carte
 * Code retour 0 seulement si tout est arrivé ; toute attente est bornée. */
#include <cjson/cJSON.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "web.h"

static int status(void) {
  static char line[16384];
  if (board_command("json")) return 1;
  while (board_read_line(line, sizeof line, 5000) == 1) {
    if (strncmp(line, "{\"uptime_s\"", 11) != 0) continue; /* un log */
    cJSON *json = cJSON_Parse(line);
    const cJSON *rtc = cJSON_GetObjectItem(json, "rtc");
    const cJSON *soc = cJSON_GetObjectItem(json, "victron_soc");
    if (!cJSON_IsNumber(rtc)) {
      cJSON_Delete(json);
      return 1;
    }
    printf("%.0f %d\n", rtc->valuedouble, cJSON_IsNumber(soc) ? (int)soc->valuedouble : -1);
    cJSON_Delete(json);
    return 0;
  }
  return 1;
}

static void print_line(const char *line) { fprintf(stderr, "%s\n", line); }

static int put(const char *path) {
  static char data[128 * 1024 + 1]; /* la carte refuse plus de 128 Ko */
  FILE *f = fopen(path, "rb");
  if (!f) return 1;
  size_t len = fread(data, 1, sizeof data, f);
  fclose(f);
  if (!len || len == sizeof data) return 1;
  return board_upload("img put", data, len, print_line) ? 1 : 0;
}

static int get(const char *path) {
  static char data[128 * 1024];
  long len = -1;
  /* une ligne de log tombée au milieu fausse le CRC : on recommence */
  for (int i = 0; i < 3 && len < 0; i++) len = board_get_image(data, sizeof data, print_line);
  if (len < 0) return 1;
  FILE *f = fopen(path, "wb");
  if (!f) return 1;
  const int ok = fwrite(data, 1, len, f) == (size_t)len;
  return fclose(f) == 0 && ok ? 0 : 1;
}

static int usage(void) {
  fprintf(stderr,
          "usage: dashboard serve [-p PORT] [-l IP:PORT] [-w DOSSIER_WEB] [-d telemetry.db] [-m PHOTOS] [-i S]\n"
          "       dashboard <port> status | history <N> | csv history|eventlog [N] | put <fichier> | get <fichier>\n");
  return 2;
}

int main(int argc, char **argv) {
  if (argc >= 2 && strcmp(argv[1], "serve") == 0) return web_serve(argc - 1, argv + 1);
  if (argc < 3) return usage();
  if (board_open(argv[1])) {
    perror(argv[1]);
    return 1;
  }
  const char *command = argv[2];
  if (strcmp(command, "status") == 0) return status();
  if (strcmp(command, "history") == 0 && argc == 4) {
    long n = atol(argv[3]);
    return n < 1 || board_dump("history", n, 1, stdout) ? 1 : 0;
  }
  if (strcmp(command, "csv") == 0 && argc >= 4)
    return board_dump(argv[3], argc > 4 ? atol(argv[4]) : 0, 0, stdout) ? 1 : 0;
  if (strcmp(command, "put") == 0 && argc == 4) return put(argv[3]);
  if (strcmp(command, "get") == 0 && argc == 4) return get(argv[3]);
  return usage();
}
