// Analyseur de requêtes HTTP : une requête arrive découpée n'importe comment et vient de n'importe qui.
#include <unity.h>
#include "net/HttpRequest.h"
#include <string>

static HttpRequest req;

void setUp() { req.reset(); }
void tearDown() {}

// Nombre d'octets lus avant la fin de la requête, -1 si elle n'est pas finie.
static int feed(const std::string& s) {
  for (size_t i = 0; i < s.size(); i++) {
    if (req.feed(s[i])) return (int)i + 1;
  }
  return -1;
}

static void test_get() {
  const std::string r = "GET /status HTTP/1.1\r\nHost: x\r\n\r\n";
  TEST_ASSERT_EQUAL((int)r.size(), feed(r));
  TEST_ASSERT_EQUAL(0, req.error());
  TEST_ASSERT_TRUE(req.method() == HttpMethod::Get);
  TEST_ASSERT_EQUAL_STRING("/status", req.path());
}

static void test_query_ignored() {
  feed("GET /status?t=12 HTTP/1.1\r\n\r\n");
  TEST_ASSERT_EQUAL_STRING("/status", req.path());
}

static void test_post_body() {
  const std::string r = "POST / HTTP/1.1\r\ncontent-LENGTH: 11\r\n\r\nrelay 1 off";
  TEST_ASSERT_EQUAL((int)r.size(), feed(r));
  TEST_ASSERT_EQUAL(0, req.error());
  TEST_ASSERT_TRUE(req.method() == HttpMethod::Post);
  TEST_ASSERT_EQUAL_STRING("relay 1 off", req.body());
}

static void test_truncated_request_not_done() {
  TEST_ASSERT_EQUAL(-1, feed("GET /status HTTP/1.1\r\nHost: x\r\n"));
  req.reset();
  TEST_ASSERT_EQUAL(-1, feed("POST / HTTP/1.1\r\nContent-Length: 6\r\n\r\nupti"));
}

static void test_body_limits() {
  const std::string max(HTTP_BODY_MAX - 1, 'a');
  feed("POST / HTTP/1.1\r\nContent-Length: " + std::to_string(max.size()) + "\r\n\r\n" + max);
  TEST_ASSERT_EQUAL(0, req.error());
  TEST_ASSERT_EQUAL_STRING(max.c_str(), req.body());
  req.reset();
  feed("POST / HTTP/1.1\r\nContent-Length: " + std::to_string(HTTP_BODY_MAX) + "\r\n\r\n");
  TEST_ASSERT_EQUAL(413, req.error());
  req.reset();
  feed("POST / HTTP/1.1\r\nContent-Length: 99999999999999999999\r\n\r\n");
  TEST_ASSERT_EQUAL(413, req.error());
}

static void test_bad_requests() {
  struct { const char* text; int code; } cases[] = {
    {"\r\n", 400}, {"GET\r\n", 400}, {"GET /\r\n", 400}, {"GET status HTTP/1.1\r\n", 400}, {"GET / FTP/1\r\n", 400},
    {"POST / HTTP/1.1\r\n\r\n", 411},
    {"POST / HTTP/1.1\r\nContent-Length: -5\r\n", 400}, {"POST / HTTP/1.1\r\nContent-Length: abc\r\n", 400},
    {"GET /un-chemin-beaucoup-trop-long HTTP/1.1\r\n", 400},
  };
  for (auto& c : cases) {
    req.reset();
    TEST_ASSERT_NOT_EQUAL_MESSAGE(-1, feed(c.text), c.text);
    TEST_ASSERT_EQUAL_MESSAGE(c.code, req.error(), c.text);
  }
}

static void test_long_lines_cut() {
  feed("GET /config HTTP/1.1\r\nCookie: " + std::string(5000, 'x') + "\r\n\r\n");
  TEST_ASSERT_EQUAL(0, req.error());
  TEST_ASSERT_EQUAL_STRING("/config", req.path());
  req.reset();
  feed("GET /" + std::string(5000, 'x') + " HTTP/1.1\r\n");
  TEST_ASSERT_EQUAL(400, req.error());
}

static void test_reset_forgets_previous() {
  feed("POST / HTTP/1.1\r\nContent-Length: 6\r\n\r\nreboot");
  req.reset();
  feed("POST / HTTP/1.1\r\nContent-Length: 0\r\n\r\n");
  TEST_ASSERT_EQUAL(0, req.error());
  TEST_ASSERT_EQUAL_STRING("", req.body());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_get);
  RUN_TEST(test_query_ignored);
  RUN_TEST(test_post_body);
  RUN_TEST(test_truncated_request_not_done);
  RUN_TEST(test_body_limits);
  RUN_TEST(test_bad_requests);
  RUN_TEST(test_long_lines_cut);
  RUN_TEST(test_reset_forgets_previous);
  return UNITY_END();
}
