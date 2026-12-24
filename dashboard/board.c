#define _DEFAULT_SOURCE
#include "board.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <string.h>
#include <sys/file.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static int fd = -1;
static char pending[16384]; /* octets reçus, pas encore consommés */
static size_t pending_len;

static long now_ms(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return t.tv_sec * 1000L + t.tv_nsec / 1000000;
}

int board_fd(void) { return fd; }

void board_close(void) {
  if (fd >= 0) close(fd);
  fd = -1;
  pending_len = 0;
}

int board_open(const char *port) {
  struct termios t;
  fd = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) return -1;
  /* flock : deux programmes sur le même port se voleraient les réponses */
  if (flock(fd, LOCK_EX | LOCK_NB) || tcgetattr(fd, &t)) {
    board_close();
    return -1;
  }
  cfmakeraw(&t); /* ni écho ni XON/XOFF : ils corrompraient le binaire */
  t.c_cflag |= CLOCAL | CREAD;
  cfsetspeed(&t, B115200);
  if (tcsetattr(fd, TCSANOW, &t)) {
    board_close();
    return -1;
  }
  tcflush(fd, TCIFLUSH);
  return 0;
}

/* Ajoute à `pending` ce qui arrive. 1 : reçu, 0 : rien, -1 : port perdu (reboot de la carte). */
static int fill(int timeout_ms) {
  if (fd < 0) return -1;
  struct pollfd p = {fd, POLLIN, 0};
  if (poll(&p, 1, timeout_ms) == 0) return 0;
  ssize_t n = read(fd, pending + pending_len, sizeof pending - pending_len);
  if (n > 0) {
    pending_len += n;
    return 1;
  }
  if (n < 0 && errno == EAGAIN) return 0;
  board_close();
  return -1;
}

static void consume(size_t n) {
  memmove(pending, pending + n, pending_len - n);
  pending_len -= n;
}

static int read_exact(void *dst, size_t n) {
  while (pending_len < n)
    if (fill(5000) <= 0) return -1;
  memcpy(dst, pending, n);
  consume(n);
  return 0;
}

int board_read_line(char *line, size_t size, int timeout_ms) {
  const long end = now_ms() + timeout_ms;
  for (;;) {
    char *newline = memchr(pending, '\n', pending_len);
    if (newline || pending_len == sizeof pending) {
      size_t len = newline ? (size_t)(newline - pending) : pending_len;
      size_t keep = len < size - 1 ? len : size - 1;
      memcpy(line, pending, keep);
      if (keep && line[keep - 1] == '\r') keep--;
      line[keep] = '\0';
      consume(newline ? len + 1 : len);
      return 1;
    }
    long left = end - now_ms();
    int got = fill(left > 0 ? left : 0);
    if (got < 0) return -1;
    if (got == 0 && left <= 0) return 0;
  }
}

int board_send(const void *data, size_t len) {
  const char *p = data;
  while (len) {
    struct pollfd f = {fd, POLLOUT | POLLIN, 0};
    if (fd < 0 || poll(&f, 1, 10000) <= 0) return -1;
    if (f.revents & (POLLERR | POLLHUP)) {
      board_close();
      return -1;
    }
    /* lire pendant qu'on écrit : sinon la carte et le PC peuvent se bloquer l'un l'autre */
    if ((f.revents & POLLIN) && pending_len < sizeof pending && fill(0) < 0) return -1;
    if (f.revents & POLLOUT) {
      ssize_t n = write(fd, p, len < 256 ? len : 256);
      if (n < 0 && errno != EAGAIN) return -1;
      if (n > 0) {
        p += n;
        len -= n;
      }
    }
  }
  return 0;
}

int board_command(const char *cmd) {
  char line[256];
  int len = snprintf(line, sizeof line, "%s\n", cmd);
  if (len >= (int)sizeof line) return -1;
  return board_send(line, len);
}

static int starts_with(const char *line, const char *prefix) {
  return strncmp(line, prefix, strlen(prefix)) == 0;
}

/* Attend la ligne attendue. Les logs intercalés sont sautés. */
static int wait_for(const char *expected, int timeout_ms, line_fn on_line) {
  char line[256];
  const long end = now_ms() + timeout_ms;
  long left;
  while ((left = end - now_ms()) > 0 && board_read_line(line, sizeof line, left) == 1) {
    on_line(line);
    if (starts_with(line, expected)) return 0;
    if (starts_with(line, "ERREUR") || starts_with(line, "Échec")) return -1;
  }
  return -1;
}

int board_upload(const char *kind, const void *data, size_t len, line_fn on_line) {
  /* commande, ligne « prête à recevoir », ligne de réussite */
  static const char *const protocols[][3] = {
      {"ota", "OK", "OTA OK"},
      {"img put", "READY", "Image en ROM"},
  };
  for (size_t i = 0; i < sizeof protocols / sizeof protocols[0]; i++) {
    if (strcmp(kind, protocols[i][0]) != 0) continue;
    char cmd[32];
    snprintf(cmd, sizeof cmd, "%s %zu", kind, len);
    if (board_command(cmd) || wait_for(protocols[i][1], 10000, on_line)) return -1;
    if (board_send(data, len)) return -1;
    return wait_for(protocols[i][2], 180000, on_line);
  }
  return -1;
}

/* Mêmes dispositions que le firmware (include/hal/eeprom/). */
typedef struct __attribute__((packed)) {
  uint32_t ts;
  int16_t bat_mv, bat_ma, sol_mv, sol_ma;
  int16_t temp_in_c10;
  uint8_t hum_in;
  int16_t temp_out_c10;
  uint8_t hum_out;
  uint32_t uptime_s;
} TelemetryRecord;
_Static_assert(sizeof(TelemetryRecord) == 22, "TelemetryRecord a changé");

typedef struct __attribute__((packed)) {
  uint32_t ts;
  uint16_t code;
  int32_t data[5];
} EventRecord;
_Static_assert(sizeof(EventRecord) == 26, "EventLogRecord a changé");

/* Mesure absente (-32768, 0xFF) : NULL en SQL, vide en CSV. */
static void optional(FILE *out, int present, int value, int sql) {
  if (present) fprintf(out, ",%d", value);
  else fputs(sql ? ",NULL" : ",", out);
}

static void print_telemetry(FILE *out, const TelemetryRecord *r, int sql) {
  fprintf(out, sql ? "INSERT OR IGNORE INTO telemetry VALUES(%u" : "%u", (unsigned)r->ts);
  fprintf(out, ",%d,%d,%d,%d", r->bat_mv, r->bat_ma, r->sol_mv, r->sol_ma);
  optional(out, r->temp_in_c10 != INT16_MIN, r->temp_in_c10, sql);
  optional(out, r->hum_in != 0xFF, r->hum_in, sql);
  optional(out, r->temp_out_c10 != INT16_MIN, r->temp_out_c10, sql);
  optional(out, r->hum_out != 0xFF, r->hum_out, sql);
  fprintf(out, ",%u%s\n", (unsigned)r->uptime_s, sql ? ");" : "");
}

/* Le dump commence par un mot magique ; des lignes de log peuvent le précéder. */
static int find_magic(const char *magic) {
  char window[4] = {0};
  for (int i = 0; i < 4096; i++) {
    memmove(window, window + 1, 3);
    if (read_exact(window + 3, 1)) return -1;
    if (memcmp(window, magic, 4) == 0) return 0;
  }
  return -1;
}

int board_dump(const char *kind, long n, int sql, FILE *out) {
  const int history = strcmp(kind, "history") == 0;
  if (!history && (strcmp(kind, "eventlog") != 0 || sql)) return -1;

  char cmd[48];
  if (n > 0) snprintf(cmd, sizeof cmd, "%s dump %ld", kind, n);
  else snprintf(cmd, sizeof cmd, "%s dump", kind);

  uint16_t header[2]; /* taille d'un record, nombre (petit-boutiste, comme le PC et le BBB) */
  const size_t size = history ? sizeof(TelemetryRecord) : sizeof(EventRecord);
  if (board_command(cmd) || find_magic(history ? "HLET" : "GLVE") || read_exact(header, sizeof header)) return -1;
  if (header[0] != size) {
    fprintf(stderr, "record de %u octets, %zu attendus : firmware et dashboard désynchronisés\n", header[0], size);
    return -1;
  }

  if (!sql)
    fputs(history ? "timestamp,bat_mV,bat_mA,sol_mV,sol_mA,temp_in_c10,hum_in,temp_out_c10,hum_out,uptime_s\n"
                  : "timestamp,code,data0,data1,data2,data3,data4\n",
          out);
  for (unsigned i = 0; i < header[1]; i++) {
    if (history) {
      TelemetryRecord r;
      if (read_exact(&r, sizeof r)) return -1;
      print_telemetry(out, &r, sql);
    } else {
      EventRecord r;
      if (read_exact(&r, sizeof r)) return -1;
      fprintf(out, "%u,%u,%d,%d,%d,%d,%d\n", (unsigned)r.ts, r.code, r.data[0], r.data[1], r.data[2], r.data[3],
              r.data[4]);
    }
  }
  return 0;
}

/* Comme zlib.crc32() et crc32_ieee() du firmware. */
static uint32_t crc32_of(const uint8_t *p, size_t n) {
  uint32_t crc = 0xFFFFFFFFu;
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) crc = (crc >> 1) ^ (crc & 1 ? 0xEDB88320u : 0);
  }
  return ~crc;
}

long board_get_image(void *data, size_t size, line_fn on_line) {
  char line[256];
  unsigned long len;
  unsigned crc;
  if (board_command("img get")) return -1;
  while (board_read_line(line, sizeof line, 5000) == 1) {
    if (sscanf(line, "IMG %lu %8x", &len, &crc) != 2) {
      on_line(line); /* un log, ou la raison du refus */
      continue;
    }
    if (len > size) return -1;
    /* par morceaux : read_exact ne va pas au-delà de son tampon */
    for (size_t done = 0; done < len;) {
      const size_t n = len - done < 256 ? len - done : 256;
      if (read_exact((uint8_t *)data + done, n)) return -1;
      done += n;
    }
    if (crc32_of(data, len) == crc) return (long)len;
    /* décalé par un log : jeter la fin de l'image, sinon elle serait prise pour des lignes */
    pending_len = 0;
    for (int i = 0; i < 100 && fill(200) > 0; i++) pending_len = 0;
    return -1;
  }
  return -1;
}
