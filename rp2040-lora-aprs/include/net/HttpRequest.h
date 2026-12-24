#pragma once

#include <stddef.h>
#include <stdint.h>

#define HTTP_PATH_MAX 24
#define HTTP_BODY_MAX 160  // une commande CLI
#define HTTP_LINE_MAX 80   // au-delà, la fin de la ligne est ignorée (User-Agent, cookies...)

enum class HttpMethod : uint8_t { Get, Post, Other };

// Lit une requête HTTP octet par octet : peu importe comment le réseau la découpe.
class HttpRequest {
public:
  void reset();
  // Renvoie true quand la requête est complète ou refusée (voir error()) : les octets suivants sont ignorés.
  bool feed(char c);

  int error() const { return _error; }  // 0 ou code HTTP (400, 411, 413)
  HttpMethod method() const { return _method; }
  const char* path() const { return _path; }
  char* body() { return _body; }

private:
  enum class Step : uint8_t { RequestLine, Headers, Body, Done };

  Step _step = Step::RequestLine;
  HttpMethod _method = HttpMethod::Other;
  int _error = 0;
  long _content_length = -1;  // -1 : absent
  size_t _line_len = 0;
  size_t _body_len = 0;
  char _line[HTTP_LINE_MAX] = {};
  char _path[HTTP_PATH_MAX] = {};
  char _body[HTTP_BODY_MAX] = {};

  void onLine();
  void onRequestLine();
  void onHeadersEnd();
  void fail(int code);
};
