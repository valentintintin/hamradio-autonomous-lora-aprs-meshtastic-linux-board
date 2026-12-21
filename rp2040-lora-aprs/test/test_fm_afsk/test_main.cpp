#include <unity.h>
#include <vector>
#include <string.h>
#include <string>
#include "fm/FmAfsk.h"

void setUp() {}
void tearDown() {}

struct VecSink : FmSink {
  std::vector<FmEvent> ev;
  void put(uint16_t hz, uint32_t dur) override { ev.push_back({dur, hz}); }
  uint64_t total() const {
    uint64_t t = 0;
    for (auto& e : ev) t += e.dur;
    return t;
  }
};

static std::vector<uint8_t> ui(const char* tnc2) {
  uint8_t buf[FM_AX25_MAX_FRAME];
  size_t n = fmAx25Ui(buf, sizeof(buf), tnc2);
  return std::vector<uint8_t>(buf, buf + n);
}

// Bits NRZI des événements (un événement = un bit de 833,33 µs ; 1200 Hz au repos).
static std::vector<int> nrziBits(const VecSink& s) {
  std::vector<int> bits;
  uint16_t prev = FM_AFSK_MARK_HZ;
  for (auto& e : s.ev) {
    TEST_ASSERT_TRUE(e.hz == FM_AFSK_MARK_HZ || e.hz == FM_AFSK_SPACE_HZ);
    TEST_ASSERT_UINT32_WITHIN(1, 13333, e.dur);  // 833,33 µs en unités de 1/16 µs
    bits.push_back(e.hz == prev ? 1 : 0);
    prev = e.hz;
  }
  return bits;
}

// Décodeur HDLC indépendant du générateur : fanions (0111 1110), débourrage, octets poids faible d'abord.
// Rend les octets de la dernière trame (FCS compris) et le nombre de fanions vus.
static std::vector<uint8_t> decode(const VecSink& s, int* flags = nullptr) {
  std::vector<uint8_t> frame;
  std::vector<int> cur;
  int ones = 0, nflags = 0;
  for (int b : nrziBits(s)) {
    if (b) {
      cur.push_back(1);
      TEST_ASSERT_TRUE_MESSAGE(++ones < 7, "abort HDLC dans la trame");
      continue;
    }
    if (ones == 6) {  // fin d'un fanion : son 0 de tête et ses six 1 sont déjà dans cur
      nflags++;
      cur.resize(cur.size() >= 7 ? cur.size() - 7 : 0);
      if (cur.size() >= 16 && cur.size() % 8 == 0) {
        frame.clear();
        for (size_t i = 0; i < cur.size(); i += 8) {
          uint8_t v = 0;
          for (int k = 0; k < 8; k++) v |= cur[i + k] << k;
          frame.push_back(v);
        }
      }
      cur.clear();
    } else if (ones != 5) {  // cinq 1 puis 0 : bit de bourrage, ignoré
      cur.push_back(0);
    }
    ones = 0;
  }
  if (flags) *flags = nflags;
  return frame;
}

static void test_crc16_x25_check_value() {
  const uint8_t d[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  TEST_ASSERT_EQUAL_HEX16(0x906E, fmCrc16(d, 9));  // valeur de contrôle de CRC-16/X.25
}

static void test_crc16_residue_of_frame_with_fcs() {
  auto f = ui("F4ISE-7>APRS,WIDE1-1:>test");
  uint16_t fcs = fmCrc16(f.data(), f.size());
  f.push_back(fcs & 0xFF);
  f.push_back(fcs >> 8);
  TEST_ASSERT_EQUAL_HEX16(0x0F47, fmCrc16(f.data(), f.size()));  // résidu magique 0xF0B8 avant l'inversion finale
}

static void test_ax25_ui_known_bytes() {
  auto f = ui("N0CALL>APRS,WIDE1-1:>hi");
  const uint8_t expected[] = {
    0x82, 0xA0, 0xA4, 0xA6, 0x40, 0x40, 0x60,  // APRS-0
    0x9C, 0x60, 0x86, 0x82, 0x98, 0x98, 0x60,  // N0CALL-0
    0xAE, 0x92, 0x88, 0x8A, 0x62, 0x40, 0x63,  // WIDE1-1, dernière adresse (bit de fin)
    0x03, 0xF0, '>', 'h', 'i'};
  TEST_ASSERT_EQUAL_size_t(sizeof(expected), f.size());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, f.data(), sizeof(expected));
}

static void test_ax25_ui_no_path_ssid_and_repeated_bit() {
  auto f = ui("f4ise-7>apwm:x");
  TEST_ASSERT_EQUAL_size_t(7 + 7 + 2 + 1, f.size());
  TEST_ASSERT_EQUAL_HEX8(0x60, f[6]);                 // destination SSID 0, pas la dernière
  TEST_ASSERT_EQUAL_HEX8(0x60 | (7 << 1) | 1, f[13]);  // source SSID 7, dernière adresse
  TEST_ASSERT_EQUAL_HEX8('F' << 1, f[7]);              // minuscules passées en majuscules
  auto g = ui("N0CALL>APRS,DIGI*,WIDE2-2:x");
  TEST_ASSERT_EQUAL_HEX8(0xE0, g[20]);              // DIGI*, bit H, pas la dernière
  TEST_ASSERT_EQUAL_HEX8(0x60 | (2 << 1) | 1, g[27]);  // WIDE2-2 dernière
}

static void test_ax25_ui_rejects_invalid() {
  uint8_t buf[FM_AX25_MAX_FRAME];
  TEST_ASSERT_EQUAL_size_t(0, fmAx25Ui(buf, sizeof(buf), "sans separateur"));
  TEST_ASSERT_EQUAL_size_t(0, fmAx25Ui(buf, sizeof(buf), "N0CALL>APRS"));          // pas de ':'
  TEST_ASSERT_EQUAL_size_t(0, fmAx25Ui(buf, sizeof(buf), "TROPLONG1>APRS:x"));     // indicatif de plus de 6 caractères
  TEST_ASSERT_EQUAL_size_t(0, fmAx25Ui(buf, sizeof(buf), "N0CALL-16>APRS:x"));     // SSID > 15
  TEST_ASSERT_EQUAL_size_t(0, fmAx25Ui(buf, sizeof(buf), ">APRS:x"));              // source vide
  TEST_ASSERT_EQUAL_size_t(0, fmAx25Ui(buf, 10, "N0CALL>APRS:x"));                 // tampon trop petit
  TEST_ASSERT_EQUAL_size_t(0, fmAx25Ui(buf, sizeof(buf), "N0CALL>APRS,A,B,C,D,E,F,G,H,I:x"));  // plus de 8 relais
}

static void test_afsk_flag_nrzi_tones_and_bit_duration() {
  VecSink s;
  const uint8_t f[] = {0xFF};
  fmAfsk(s, f, 1, 3);
  // fanion 0x7E = 0,1,1,1,1,1,1,0 (poids faible d'abord), NRZI depuis 1200 : 2200 x7 puis 1200
  const uint16_t expected[8] = {2200, 2200, 2200, 2200, 2200, 2200, 2200, 1200};
  for (int i = 0; i < 8; i++) TEST_ASSERT_EQUAL_UINT16(expected[i], s.ev[i].hz);
  for (auto& e : s.ev) TEST_ASSERT_UINT32_WITHIN(1, 13333, e.dur);
}

static void test_afsk_bit_stuffing_vector() {
  VecSink s;
  const uint8_t f[] = {0xFF};  // 8 uns : un 0 inséré après le cinquième
  fmAfsk(s, f, 1, 2);
  auto bits = nrziBits(s);
  const int expected[9] = {1, 1, 1, 1, 1, 0, 1, 1, 1};  // après 2 fanions (16 bits)
  for (int i = 0; i < 9; i++) TEST_ASSERT_EQUAL_INT(expected[i], bits[16 + i]);
  const int flag[8] = {0, 1, 1, 1, 1, 1, 1, 0};
  for (int i = 0; i < 16; i++) TEST_ASSERT_EQUAL_INT(flag[i % 8], bits[i]);
}

static void test_afsk_duration_exact_without_drift() {
  VecSink s;
  auto f = ui("F4ISE-7>APRS,WIDE1-1:!4852.00N/00220.00E-Test AFSK 1200 bauds");
  fmAfsk(s, f.data(), f.size(), 45);
  const uint64_t bits = s.ev.size();
  const double ideal = bits * 16e6 / 1200.0;  // unités de 1/16 µs
  TEST_ASSERT_TRUE(bits > 45 * 8);
  TEST_ASSERT_UINT64_WITHIN(1, (uint64_t)ideal, s.total());  // à 1 unité près, soit bien en deçà de 0,01 %
  TEST_ASSERT_TRUE((double)(s.total() > ideal ? s.total() - ideal : ideal - s.total()) / ideal < 1e-4);
}

static void test_afsk_roundtrip_decodes_to_same_frame_with_valid_fcs() {
  auto f = ui("F4ISE-7>APRS,WIDE1-1:!4852.00N/00220.00E-Test~}\x7e\xff");  // octets 0x7E/0xFF : bourrage dense
  VecSink s;
  fmAfsk(s, f.data(), f.size(), 10);
  int flags = 0;
  auto d = decode(s, &flags);
  TEST_ASSERT_EQUAL_INT(10 + 2, flags);  // préambule + fanion de fin + 1 de queue
  TEST_ASSERT_EQUAL_size_t(f.size() + 2, d.size());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(f.data(), d.data(), f.size());
  uint16_t fcs = fmCrc16(f.data(), f.size());
  TEST_ASSERT_EQUAL_HEX8(fcs & 0xFF, d[f.size()]);
  TEST_ASSERT_EQUAL_HEX8(fcs >> 8, d[f.size() + 1]);
  TEST_ASSERT_EQUAL_HEX16(0xF0B8, (uint16_t)~fmCrc16(d.data(), d.size()));  // résidu AX.25 : trame + FCS valides
}

static void test_afsk_roundtrip_all_ones_and_empty() {
  const uint8_t ones[] = {0xFF, 0xFF, 0xFF, 0x1F, 0x7C};
  VecSink s;
  fmAfsk(s, ones, sizeof(ones), 2);
  auto d = decode(s);
  TEST_ASSERT_EQUAL_size_t(sizeof(ones) + 2, d.size());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(ones, d.data(), sizeof(ones));
  VecSink none;
  fmAfsk(none, ones, 0, 5);  // trame vide ou trop grande : rien d'émis
  fmAfsk(none, ones, FM_AX25_MAX_FRAME + 1, 5);
  TEST_ASSERT_EQUAL_size_t(0, none.ev.size());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_crc16_x25_check_value);
  RUN_TEST(test_crc16_residue_of_frame_with_fcs);
  RUN_TEST(test_ax25_ui_known_bytes);
  RUN_TEST(test_ax25_ui_no_path_ssid_and_repeated_bit);
  RUN_TEST(test_ax25_ui_rejects_invalid);
  RUN_TEST(test_afsk_flag_nrzi_tones_and_bit_duration);
  RUN_TEST(test_afsk_bit_stuffing_vector);
  RUN_TEST(test_afsk_duration_exact_without_drift);
  RUN_TEST(test_afsk_roundtrip_decodes_to_same_frame_with_valid_fcs);
  RUN_TEST(test_afsk_roundtrip_all_ones_and_empty);
  return UNITY_END();
}
