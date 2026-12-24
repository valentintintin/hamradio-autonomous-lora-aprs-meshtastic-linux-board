/* Dialogue avec la carte RP2040 par son CLI USB (rp2040-lora-aprs/src/cli).
 * Aucune protection entre threads ici : le serveur web tient un verrou autour de chaque appel. */
#ifndef BOARD_H
#define BOARD_H

#include <stddef.h>
#include <stdio.h>

typedef void (*line_fn)(const char *line); /* appelée pour chaque ligne reçue pendant un envoi */

int board_open(const char *port); /* 0 : ouvert et réservé (un seul programme à la fois) */
void board_close(void);
int board_fd(void); /* -1 si fermé */

/* Les fonctions suivantes renvoient 0 si tout va bien, -1 sinon (sauf board_read_line). */
int board_send(const void *data, size_t len);
int board_command(const char *cmd); /* ajoute la fin de ligne */
int board_read_line(char *line, size_t size, int timeout_ms); /* 1 : une ligne, 0 : rien, -1 : port perdu */

/* kind : "ota" ou "img put" */
int board_upload(const char *kind, const void *data, size_t len, line_fn on_line);

/* Image en ROM (`img get`) dans data. Taille, ou -1 : pas d'image, transfert incomplet ou CRC faux. */
long board_get_image(void *data, size_t size, line_fn on_line);

/* kind : "history" ou "eventlog". n = 0 : tout. sql : des INSERT au lieu d'un CSV (history seulement). */
int board_dump(const char *kind, long n, int sql, FILE *out);

#endif
