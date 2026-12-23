/* Serveur web (civetweb). Deux verrous :
 *   port_mutex : qui parle à la carte (la boucle de lecture, ou une requête qui écrit) ;
 *   data_mutex : la console et la dernière télémétrie (tenu très brièvement). */
#define _DEFAULT_SOURCE
#include "web.h"

#include <cjson/cJSON.h>
#include <civetweb.h>
#include <dirent.h>
#include <poll.h>
#include <pthread.h>
#include <sqlite3.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>

#include "board.h"

#define CMD_MAX 159 /* CLI_LINE_MAX - 1 (task_cli.cpp) : au-delà, le firmware tronque */
#define CONSOLE_LINES 6000 /* `history` en entier tient */
#define LINE_LEN 256
#define UPLOAD_MAX (2 * 1024 * 1024)
#define PHOTOS_MAX 24

static const char *port_path, *db_path = "telemetry.db", *photos_dir = "photos";
static pthread_mutex_t port_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t data_mutex = PTHREAD_MUTEX_INITIALIZER;
static char console[CONSOLE_LINES][LINE_LEN];
static long console_count; /* lignes depuis le démarrage */
static cJSON *telemetry;   /* dernière réponse à `json` */
static time_t telemetry_time;

static void console_add(const char *line) {
  cJSON *json = strncmp(line, "{\"uptime_s\"", 11) == 0 ? cJSON_Parse(line) : NULL;
  pthread_mutex_lock(&data_mutex);
  if (json) { /* à part : la télémétrie périodique ne noie pas la console */
    cJSON_Delete(telemetry);
    telemetry = json;
    telemetry_time = time(NULL);
  } else {
    snprintf(console[console_count % CONSOLE_LINES], LINE_LEN, "%s", line);
    console_count++;
  }
  pthread_mutex_unlock(&data_mutex);
}

static long console_position(void) {
  pthread_mutex_lock(&data_mutex);
  long n = console_count;
  pthread_mutex_unlock(&data_mutex);
  return n;
}

/* Envoie l'objet puis le libère. */
static int send_json(struct mg_connection *c, cJSON *json) {
  char *text = cJSON_PrintUnformatted(json);
  cJSON_Delete(json);
  if (!text) {
    mg_send_http_error(c, 500, "mémoire");
    return 500;
  }
  mg_send_http_ok(c, "application/json; charset=utf-8", (long long)strlen(text));
  mg_write(c, text, strlen(text));
  cJSON_free(text);
  return 200;
}

static int fail(struct mg_connection *c, int status, const char *message) {
  mg_send_http_error(c, status, "%s", message);
  return status;
}

static long query_number(struct mg_connection *c, const char *name, long fallback) {
  const char *query = mg_get_request_info(c)->query_string;
  char value[24];
  if (!query || mg_get_var(query, strlen(query), name, value, sizeof value) <= 0) return fallback;
  return atol(value);
}

static int get_telemetry(struct mg_connection *c, void *unused) {
  (void)unused;
  cJSON *out = cJSON_CreateObject();
  cJSON_AddBoolToObject(out, "connected", board_fd() >= 0);
  pthread_mutex_lock(&data_mutex);
  if (telemetry) {
    cJSON_AddNumberToObject(out, "age_s", (double)(time(NULL) - telemetry_time));
    cJSON_AddItemToObject(out, "data", cJSON_Duplicate(telemetry, 1));
  }
  pthread_mutex_unlock(&data_mutex);
  return send_json(c, out);
}

static int get_lines(struct mg_connection *c, void *unused) {
  (void)unused;
  long after = query_number(c, "after", 0);
  cJSON *out = cJSON_CreateObject();
  cJSON *lines = cJSON_AddArrayToObject(out, "lines");
  pthread_mutex_lock(&data_mutex);
  if (after < 0 || after > console_count) after = 0; /* serveur redémarré */
  if (console_count - after > CONSOLE_LINES) after = console_count - CONSOLE_LINES;
  for (long i = after; i < console_count; i++)
    cJSON_AddItemToArray(lines, cJSON_CreateString(console[i % CONSOLE_LINES]));
  cJSON_AddNumberToObject(out, "next", (double)console_count);
  pthread_mutex_unlock(&data_mutex);
  return send_json(c, out);
}

/* Courbes : moyennes par tranche (400 points au plus), sur les N dernières heures de la base. */
static int get_history(struct mg_connection *c, void *unused) {
  (void)unused;
  static const char *sql =
      "SELECT (ts/?1)*?1, avg(bat_mv), avg(bat_ma), avg(sol_mv), avg(sol_ma),"
      " avg(temp_in_c10)/10.0, avg(temp_out_c10)/10.0, avg(hum_in), avg(hum_out)"
      " FROM telemetry WHERE ts > (SELECT max(ts) FROM telemetry) - ?2 GROUP BY ts/?1 ORDER BY 1";
  long hours = query_number(c, "hours", 24);
  if (hours < 1 || hours > 24 * 3660) hours = 24;
  long bucket = hours * 3600 / 400;
  if (bucket < 300) bucket = 300; /* un record toutes les 5 min */

  cJSON *out = cJSON_CreateObject();
  cJSON_AddNumberToObject(out, "bucket_s", (double)bucket);
  cJSON *rows = cJSON_AddArrayToObject(out, "rows");
  sqlite3 *db = NULL;
  sqlite3_stmt *query = NULL;
  /* base absente ou vide : pas de courbe, ce n'est pas une erreur */
  if (sqlite3_open_v2(db_path, &db, SQLITE_OPEN_READONLY, NULL) == SQLITE_OK && sqlite3_busy_timeout(db, 2000) == SQLITE_OK &&
      sqlite3_prepare_v2(db, sql, -1, &query, NULL) == SQLITE_OK) {
    sqlite3_bind_int64(query, 1, bucket);
    sqlite3_bind_int64(query, 2, hours * 3600);
    while (sqlite3_step(query) == SQLITE_ROW) {
      cJSON *row = cJSON_CreateArray();
      for (int i = 0; i < sqlite3_column_count(query); i++)
        cJSON_AddItemToArray(row, sqlite3_column_type(query, i) == SQLITE_NULL
                                      ? cJSON_CreateNull()
                                      : cJSON_CreateNumber(sqlite3_column_double(query, i)));
      cJSON_AddItemToArray(rows, row);
    }
  }
  sqlite3_finalize(query);
  sqlite3_close(db);
  return send_json(c, out);
}

static int is_photo(const char *name) {
  size_t len = strlen(name);
  return name[0] != '.' && !strchr(name, '/') && !strchr(name, '\\') && len > 4 && strcasecmp(name + len - 4, ".jpg") == 0;
}

static int photo_filter(const struct dirent *entry) { return is_photo(entry->d_name); }

/* Les plus récentes d'abord : cycle.sh nomme les fichiers par date. */
static int get_photos(struct mg_connection *c, void *unused) {
  (void)unused;
  cJSON *out = cJSON_CreateArray();
  struct dirent **files = NULL;
  int n = scandir(photos_dir, &files, photo_filter, alphasort);
  for (int i = n - 1; i >= 0; i--) {
    if (i >= n - PHOTOS_MAX) cJSON_AddItemToArray(out, cJSON_CreateString(files[i]->d_name));
    free(files[i]);
  }
  free(files);
  return send_json(c, out);
}

static int get_photo(struct mg_connection *c, void *unused) {
  (void)unused;
  const char *uri = mg_get_request_info(c)->local_uri;
  const char *name = strlen(uri) > 8 ? uri + 8 : ""; /* après "/photos/" */
  char path[1024];
  if (!is_photo(name) || snprintf(path, sizeof path, "%s/%s", photos_dir, name) >= (int)sizeof path)
    return fail(c, 404, "photo inconnue");
  mg_send_mime_file(c, path, "image/jpeg");
  return 200;
}

static int get_csv(struct mg_connection *c, void *unused) {
  (void)unused;
  const char *query = mg_get_request_info(c)->query_string;
  const char *kind = query && strcmp(query, "kind=eventlog") == 0 ? "eventlog" : "history";
  char *csv = NULL;
  size_t len = 0;
  FILE *memory = open_memstream(&csv, &len);
  if (!memory) return fail(c, 500, "mémoire");
  pthread_mutex_lock(&port_mutex);
  int error = board_dump(kind, 0, 0, memory);
  pthread_mutex_unlock(&port_mutex);
  fclose(memory);
  if (error) {
    free(csv);
    return fail(c, 503, "dump impossible : carte absente ou historique indisponible");
  }
  mg_printf(c,
            "HTTP/1.1 200 OK\r\nContent-Type: text/csv\r\nContent-Disposition: attachment; filename=\"%s.csv\"\r\n"
            "Content-Length: %zu\r\nConnection: close\r\n\r\n",
            kind, len);
  mg_write(c, csv, len);
  free(csv);
  return 200;
}

/* Corps d'un POST, à libérer. NULL si refusé (la réponse est déjà envoyée). */
static char *read_body(struct mg_connection *c, long max, size_t *len) {
  const struct mg_request_info *request = mg_get_request_info(c);
  /* En-tête exigé : une page web tierce ne peut pas l'ajouter sans préflight CORS, donc pas de `reboot` forgé. */
  const char *header = mg_get_header(c, "X-Dashboard");
  if (strcmp(request->request_method, "POST") != 0 || !header || strcmp(header, "1") != 0) {
    fail(c, 403, "POST avec l'en-tête X-Dashboard: 1 requis");
    return NULL;
  }
  if (request->content_length <= 0 || request->content_length > max) {
    fail(c, 413, "taille hors limites");
    return NULL;
  }
  char *body = malloc(request->content_length + 1);
  if (!body) {
    fail(c, 500, "mémoire");
    return NULL;
  }
  size_t done = 0;
  while (done < (size_t)request->content_length) {
    int n = mg_read(c, body + done, request->content_length - done);
    if (n <= 0) {
      free(body);
      return NULL;
    }
    done += n;
  }
  body[done] = '\0';
  *len = done;
  return body;
}

/* La réponse de la carte se lit ensuite par /api/lines?after=N */
static int send_result(struct mg_connection *c, int ok, long after) {
  cJSON *out = cJSON_CreateObject();
  cJSON_AddBoolToObject(out, "ok", ok);
  cJSON_AddNumberToObject(out, "after", (double)after);
  return send_json(c, out);
}

static int post_cmd(struct mg_connection *c, void *unused) {
  (void)unused;
  size_t len;
  char *cmd = read_body(c, 4096, &len);
  if (!cmd) return 400;
  cmd[strcspn(cmd, "\r\n")] = '\0';
  if (!cmd[0] || strlen(cmd) > CMD_MAX || strlen(cmd) + 2 < len) { /* + 2 : fin de ligne tolérée */
    free(cmd);
    return fail(c, 400, "une seule ligne de 1 a 159 octets");
  }
  long after = console_position();
  pthread_mutex_lock(&port_mutex);
  int error = board_command(cmd);
  pthread_mutex_unlock(&port_mutex);
  free(cmd);
  return send_result(c, !error, after);
}

static int post_upload(struct mg_connection *c, void *unused) {
  (void)unused;
  const char *query = mg_get_request_info(c)->query_string;
  char kind[16] = "";
  if (query) mg_get_var(query, strlen(query), "cmd", kind, sizeof kind);
  size_t len;
  char *data = read_body(c, UPLOAD_MAX, &len);
  if (!data) return 400;
  long after = console_position();
  pthread_mutex_lock(&port_mutex);
  int error = board_upload(kind, data, len, console_add);
  pthread_mutex_unlock(&port_mutex);
  free(data);
  return send_result(c, !error, after);
}

/* Boucle principale : lit ce que dit la carte, la rouvre après un reboot, demande `json` périodiquement. */
static void follow_board(int period) {
  static char line[16384];
  time_t next_json = 0;
  for (;;) {
    if (board_fd() < 0) {
      pthread_mutex_lock(&port_mutex);
      int error = board_open(port_path);
      pthread_mutex_unlock(&port_mutex);
      if (error) {
        sleep(2);
        continue;
      }
      next_json = time(NULL) + 1;
    }
    struct pollfd wait = {board_fd(), POLLIN, 0};
    poll(&wait, 1, 200); /* sans le verrou : une requête peut le prendre pendant ce temps */

    pthread_mutex_lock(&port_mutex);
    while (board_read_line(line, sizeof line, 0) == 1) console_add(line);
    if (period > 0 && board_fd() >= 0 && time(NULL) >= next_json) {
      board_command("json");
      next_json = time(NULL) + (telemetry ? period : 3);
    }
    pthread_mutex_unlock(&port_mutex);
  }
}

int web_serve(int argc, char **argv) {
  const char *address = "127.0.0.1:8080"; /* 0.0.0.0:8080 ouvre au réseau, sans mot de passe */
  const char *web_dir = "www";
  int period = 30, opt;
  while ((opt = getopt(argc, argv, "p:l:w:d:m:i:")) != -1) {
    if (opt == 'p') port_path = optarg;
    else if (opt == 'l') address = optarg;
    else if (opt == 'w') web_dir = optarg;
    else if (opt == 'd') db_path = optarg;
    else if (opt == 'm') photos_dir = optarg;
    else if (opt == 'i') period = atoi(optarg);
    else return 2;
  }

  const char *options[] = {"listening_ports", address, "document_root", web_dir, "num_threads", "6",
                           "enable_directory_listing", "no", "cgi_pattern", "", NULL};
  mg_init_library(0);
  struct mg_context *server = mg_start(NULL, NULL, options);
  if (!server) {
    fprintf(stderr, "serveur web impossible sur %s (dossier %s)\n", address, web_dir);
    return 1;
  }
  mg_set_request_handler(server, "/api/telemetry$", get_telemetry, NULL);
  mg_set_request_handler(server, "/api/lines$", get_lines, NULL);
  mg_set_request_handler(server, "/api/history$", get_history, NULL);
  mg_set_request_handler(server, "/api/photos$", get_photos, NULL);
  mg_set_request_handler(server, "/api/csv$", get_csv, NULL);
  mg_set_request_handler(server, "/api/cmd$", post_cmd, NULL);
  mg_set_request_handler(server, "/api/upload$", post_upload, NULL);
  mg_set_request_handler(server, "/photos/**", get_photo, NULL);
  fprintf(stderr, "http://%s\n", address);

  if (port_path) follow_board(period);
  for (;;) pause(); /* sans carte : courbes et photos seulement */
}
