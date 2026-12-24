#include "net/HttpRequest.h"
#include <stdlib.h>
#include <string.h>
#include <strings.h>

void HttpRequest::reset() {
  _step = Step::RequestLine;
  _method = HttpMethod::Other;
  _error = 0;
  _content_length = -1;
  _line_len = 0;
  _body_len = 0;
  _path[0] = '\0';
  _body[0] = '\0';
}

void HttpRequest::fail(int code) {
  _error = code;
  _step = Step::Done;
}

bool HttpRequest::feed(char c) {
  if (_step == Step::Done) {
    return true;
  }
  if (_step == Step::Body) {
    _body[_body_len++] = c;
    _body[_body_len] = '\0';
    if ((long)_body_len >= _content_length) {
      _step = Step::Done;
    }
    return _step == Step::Done;
  }
  if (c == '\n') {
    _line[_line_len] = '\0';
    onLine();
    _line_len = 0;
  } else if (c != '\r' && _line_len < sizeof(_line) - 1) {
    _line[_line_len++] = c;
  }
  return _step == Step::Done;
}

void HttpRequest::onLine() {
  if (_step == Step::RequestLine) {
    onRequestLine();
    return;
  }
  if (_line[0] == '\0') {
    onHeadersEnd();
    return;
  }
  if (strncasecmp(_line, "Content-Length:", 15) == 0) {
    char* end;
    _content_length = strtol(_line + 15, &end, 10);
    if (end == _line + 15 || _content_length < 0) {
      fail(400);
    }
  }
}

// « GET /status HTTP/1.1 » ; ce qui suit '?' dans l'adresse est ignoré.
void HttpRequest::onRequestLine() {
  char* save = nullptr;
  const char* method = strtok_r(_line, " ", &save);
  const char* path = strtok_r(nullptr, " ", &save);
  const char* version = strtok_r(nullptr, " ", &save);
  if (!method || !path || path[0] != '/' || !version || strncmp(version, "HTTP/", 5) != 0) {
    fail(400);
    return;
  }
  if (strcmp(method, "GET") == 0) {
    _method = HttpMethod::Get;
  } else if (strcmp(method, "POST") == 0) {
    _method = HttpMethod::Post;
  }
  const size_t len = strcspn(path, "?");
  if (len >= sizeof(_path)) {
    fail(400);
    return;
  }
  memcpy(_path, path, len);
  _path[len] = '\0';
  _step = Step::Headers;
}

void HttpRequest::onHeadersEnd() {
  if (_method != HttpMethod::Post) {
    _step = Step::Done;
  } else if (_content_length < 0) {
    fail(411);
  } else if (_content_length >= (long)sizeof(_body)) {
    fail(413);
  } else {
    _step = _content_length == 0 ? Step::Done : Step::Body;
  }
}
