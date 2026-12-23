# Bibliothèques : libcivetweb-dev libcjson-dev libsqlite3-dev (Buildroot : civetweb, cjson, sqlite)
CFLAGS ?= -O2 -Wall -Wextra
LDLIBS = -lcivetweb -lcjson -lsqlite3 -lpthread

dashboard: main.c board.c web.c board.h web.h
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ main.c board.c web.c $(LDLIBS)

clean:
	rm -f dashboard
