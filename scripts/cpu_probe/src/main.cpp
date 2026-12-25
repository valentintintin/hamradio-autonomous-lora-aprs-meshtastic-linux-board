// À 133, 96 et 48 MHz : 10 s de repos, puis 10 s de vérifications d'annonces MeshCore. Lire le courant à chaque phase.
// N'émet jamais : la radio reste en reset.
#include <Arduino.h>
#include <Ed25519.h>
#include <SHA256.h>
#include <hardware/clocks.h>

#define PHASE_MS 10000

// Broches = scripts/lora_tester/platformio.ini
#define RADIO_RESET 23
#define RADIO_RXEN  17

static uint8_t private_key[32] = {0x42};
static uint8_t public_key[32];
static uint8_t signature[64];
static uint8_t advert[68];  // taille signée maximum : clé 32 + date 4 + données 32

// Empreinte calculée pour presque chaque paquet reçu (recherche des doublons).
static void testHash() {
  static uint8_t packet[184];  // taille maximum d'un paquet MeshCore
  uint8_t hash[8];
  SHA256 sha;
  const uint32_t t0 = micros();
  for (int i = 0; i < 100; i++) {
    sha.reset();
    sha.update(packet, sizeof(packet));
    sha.finalize(hash, sizeof(hash));
  }
  Serial.printf("  empreinte : moyenne %.2f ms\n", (micros() - t0) / 100 / 1000.0f);
}

static void test(uint32_t mhz) {
  if (mhz == 48) {
    set_sys_clock_48mhz();  // coupe aussi la PLL système
  } else {
    set_sys_clock_khz(mhz * 1000, true);
  }

  Serial.printf("\nCPU %d MHz\n  REPOS 10 s\n", rp2040.f_cpu() / 1000000);
  delay(PHASE_MS);

  Serial.println("  CALCUL 10 s");
  uint32_t count = 0, errors = 0, max_us = 0;
  const uint32_t start = millis();
  while (millis() - start < PHASE_MS) {
    const uint32_t t0 = micros();
    if (!Ed25519::verify(signature, public_key, advert, sizeof(advert))) {
      errors++;
    }
    max_us = max(max_us, (uint32_t)(micros() - t0));
    count++;
  }
  Serial.printf("  annonce : moyenne %.1f ms, max %.1f ms, %lu erreur(s)\n",
                (float)(millis() - start) / count, max_us / 1000.0f, (unsigned long)errors);
  testHash();
}

void setup() {
  pinMode(RADIO_RESET, OUTPUT);
  digitalWrite(RADIO_RESET, LOW);
  pinMode(RADIO_RXEN, OUTPUT);
  digitalWrite(RADIO_RXEN, LOW);
  Serial.begin(115200);

  Ed25519::derivePublicKey(public_key, private_key);
  Ed25519::sign(signature, private_key, public_key, advert, sizeof(advert));
}

void loop() {
  test(133);
  test(96);
  test(48);
}
