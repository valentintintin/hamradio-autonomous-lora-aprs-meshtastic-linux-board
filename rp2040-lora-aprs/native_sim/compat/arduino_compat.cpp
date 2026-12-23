#include "Arduino.h"
#include "SimWorld.h"

#include <mutex>
#include <string>

#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <unistd.h>
#include <sys/select.h>
#include <unordered_map>

SerialClass Serial;
RP2040 rp2040;

static const std::chrono::steady_clock::time_point g_boot_time = std::chrono::steady_clock::now();

unsigned long millis() {
  auto now = std::chrono::steady_clock::now();
  return (unsigned long)std::chrono::duration_cast<std::chrono::milliseconds>(now - g_boot_time).count();
}

unsigned long micros() {
  auto now = std::chrono::steady_clock::now();
  return (unsigned long)std::chrono::duration_cast<std::chrono::microseconds>(now - g_boot_time).count();
}

void delay(unsigned long ms) {
  if (ms == 0) {
    return;
  }
  struct timespec ts;
  ts.tv_sec = ms / 1000;
  ts.tv_nsec = (long)(ms % 1000) * 1000000L;
  nanosleep(&ts, nullptr);
}

void delayMicroseconds(unsigned int us) {
  struct timespec ts;
  ts.tv_sec = us / 1000000;
  ts.tv_nsec = (long)(us % 1000000) * 1000L;
  nanosleep(&ts, nullptr);
}

void randomSeed(unsigned long seed) {
  if (seed != 0) {
    srandom((unsigned int)seed);
  }
}

long random(long max) {
  if (max <= 0) {
    return 0;
  }
  return (long)(::random() % max);
}

long random(long min, long max) {
  if (max <= min) {
    return min;
  }
  return min + (long)(::random() % (max - min));
}

// Serial1 = liaison VE.Direct : un bloc texte valide par seconde généré depuis SimWorld
// quand le Victron simulé est présent (sinon aucun octet).
namespace {
class SimVictronSerial : public SerialClass {
public:
  int available() override { fill(); return (int)(_out.size() - _pos); }
  int read() override { fill(); return _pos < _out.size() ? (unsigned char)_out[_pos++] : -1; }
  int peek() override { fill(); return _pos < _out.size() ? (unsigned char)_out[_pos] : -1; }
  size_t readBytes(uint8_t* buf, size_t len) override {
    size_t n = 0;
    int c;
    while (n < len && (c = read()) >= 0) buf[n++] = (uint8_t)c;
    return n;
  }

private:
  void fill() {
    if (_pos < _out.size()) return;
    auto& w = SimWorld::instance();
    std::lock_guard<std::mutex> lock(w.mutex);
    if (!w.victron_present || (_started && millis() - _last < 1000)) return;
    _started = true;
    _last = millis();
    char b[256];
    const float ppv_w = w.mppt_solar_mv * w.mppt_solar_ma / 1e6f;
    int n = snprintf(b, sizeof(b), "\r\nPID\t0xA042\r\nV\t%d\r\nI\t%d\r\nVPV\t%d\r\nPPV\t%d\r\nCS\t%d\r\nSOC\t%d\r\nChecksum\t",
      (int)w.mppt_battery_mv, (int)w.mppt_battery_ma, (int)w.mppt_solar_mv, (int)ppv_w, w.victron_state, (int)(w.victron_soc_pct * 10.0f));
    uint8_t sum = 0;
    for (int i = 0; i < n; i++) sum += (uint8_t)b[i];
    b[n++] = (char)(uint8_t)(256 - sum);
    _out.assign(b, n);
    _pos = 0;
  }

  std::string _out;
  size_t _pos = 0;
  bool _started = false;
  unsigned long _last = 0;
} g_sim_serial1;
}
SerialClass& Serial1 = g_sim_serial1;

namespace {
constexpr size_t kSerialBufCap = 4096;
uint8_t g_buf[kSerialBufCap];
size_t g_buf_head = 0;
size_t g_buf_tail = 0;

size_t bufAvailable() { return g_buf_tail - g_buf_head; }

void fillFromStdin() {
  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(STDIN_FILENO, &fds);
  struct timeval tv = {0, 0};
  if (select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv) <= 0) {
    return;
  }
  if (!FD_ISSET(STDIN_FILENO, &fds)) {
    return;
  }

  if (g_buf_head > 0 && g_buf_tail == kSerialBufCap) {
    size_t remaining = bufAvailable();
    memmove(g_buf, g_buf + g_buf_head, remaining);
    g_buf_head = 0;
    g_buf_tail = remaining;
  }
  if (g_buf_tail >= kSerialBufCap) {
    return;
  }

  ssize_t n = ::read(STDIN_FILENO, g_buf + g_buf_tail, kSerialBufCap - g_buf_tail);
  if (n > 0) {
    g_buf_tail += (size_t)n;
  }
}
}  // namespace

int SerialClass::available() {
  fillFromStdin();
  return (int)bufAvailable();
}

int SerialClass::read() {
  if (bufAvailable() == 0) {
    fillFromStdin();
  }
  if (bufAvailable() == 0) {
    return -1;
  }
  return g_buf[g_buf_head++];
}

int SerialClass::peek() {
  if (bufAvailable() == 0) {
    fillFromStdin();
  }
  return bufAvailable() == 0 ? -1 : g_buf[g_buf_head];
}

size_t SerialClass::readBytes(uint8_t* buf, size_t len) {
  size_t n = 0;
  while (n < len) {
    int c = read();
    if (c < 0) {
      break;
    }
    buf[n++] = (uint8_t)c;
  }
  return n;
}

namespace {
constexpr uint8_t kMaxPins = 64;
uint8_t g_pin_mode[kMaxPins] = {0};
uint8_t g_pin_level[kMaxPins] = {0};
NativeIsr g_pin_isr[kMaxPins] = {nullptr};

// Esclave qui tient SDA bas (simHoldSdaLow).
uint8_t g_hold_sda = 255;
uint8_t g_hold_scl = 255;
int g_hold_left = 0;  // fronts SCL avant relâchement, < 0 : jamais
int g_scl_edges = 0;
}  // namespace

void simHoldSdaLow(uint8_t sda, uint8_t scl, int clocks) {
  g_hold_sda = clocks == 0 ? 255 : sda;
  g_hold_scl = scl;
  g_hold_left = clocks;
  g_scl_edges = 0;
  if (scl < kMaxPins) {
    g_pin_level[scl] = HIGH;  // repos du bus : SCL haut, pas de front compté au premier pinMode
  }
}

int simSclRisingEdges() { return g_scl_edges; }

void pinMode(uint8_t pin, uint8_t mode) {
  if (pin < kMaxPins) {
    g_pin_mode[pin] = mode;
    if (mode == INPUT_PULLUP) {
      if (pin == g_hold_scl && g_pin_level[pin] == LOW) {  // front montant de SCL : l'esclave avance d'un bit
        g_scl_edges++;
        if (g_hold_left > 0 && --g_hold_left == 0) {
          g_hold_sda = 255;
        }
      }
      g_pin_level[pin] = HIGH;  // la résistance remonte la broche ; SDA tenu par l'esclave : cf. digitalRead
    }
  }
}

void digitalWrite(uint8_t pin, uint8_t val) {
  if (pin < kMaxPins) {
    g_pin_level[pin] = val;
  }
}

int digitalRead(uint8_t pin) {
  if (pin == g_hold_sda) {
    return LOW;
  }
  return (pin < kMaxPins) ? g_pin_level[pin] : LOW;
}

void attachInterrupt(uint8_t pin, NativeIsr isr, int /*mode*/) {
  if (pin < kMaxPins) {
    g_pin_isr[pin] = isr;
  }
}

void detachInterrupt(uint8_t pin) {
  if (pin < kMaxPins) {
    g_pin_isr[pin] = nullptr;
  }
}

uint8_t digitalPinToInterrupt(uint8_t pin) { return pin; }

void RP2040::wdt_begin(uint32_t timeout_ms) { wdt_timeout_ms = timeout_ms; }
void RP2040::wdt_reset() {}

uint32_t RP2040::getFreeHeap() {
  return 128UL * 1024UL * 1024UL;
}

void RP2040::reboot() {
  fprintf(stderr, "[SIM] rp2040.reboot() ignoré en natif\n");
}

void RP2040::rebootToBootloader() {
  fprintf(stderr, "[SIM] rp2040.rebootToBootloader() ignoré en natif\n");
}
