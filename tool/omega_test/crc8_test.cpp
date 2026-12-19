#include "common/crc8.h"
#include <cstdio>

namespace {
struct Vector { const char* name; uint8_t data[8]; uint8_t length; uint8_t expect; };
}

int main() {
  const Vector vectors[] = {
    {"manual 01 06 45", {0x01, 0x06, 0x45}, 3, 0x17},
    {"query 0x36", {0x01, 0x36}, 2, 0x3D},
    {"query 0x3A", {0x01, 0x3A}, 2, 0x9E},
    {"query 0x35", {0x01, 0x35}, 2, 0xDF},
    {"query 0x27", {0x01, 0x27}, 2, 0xFE},
    {"position 0x36 reply", {0x01, 0x36, 0x00, 0x00, 0x0C, 0x80, 0x00}, 7, 0xFC},
    {"position neg 0x36 reply", {0x01, 0x36, 0x01, 0x00, 0x0C, 0x80, 0x00}, 7, 0x31},
    {"status 0x3A reply", {0x01, 0x3A, 0x03}, 3, 0xEC},
    {"speed 0x35 reply", {0x01, 0x35, 0x00, 0x00, 0x00}, 5, 0x46},
    {"current 0x27 reply", {0x01, 0x27, 0x02, 0x73}, 4, 0xCE},
    {"home flags 0x3C reply", {0x01, 0x3C, 0x02, 0x03}, 4, 0xBD},
    {"position ack 0xFD reply", {0x01, 0xFD, 0x02}, 3, 0x68},
  };
  for (const Vector& v : vectors) {
    const uint8_t got = Crc8::compute(v.data, v.length);
    if (got != v.expect) {
      std::printf("CRC8 mismatch: %s got=%02X expect=%02X\n", v.name, got, v.expect);
      return 1;
    }
  }
  bool seen[256] = {};
  for (uint8_t v : Crc8::table) seen[v] = true;
  for (bool s : seen) if (!s) { std::puts("CRC8 table not a permutation"); return 1; }
  // 单比特翻转必须改变 CRC（用 0x36 应答的一帧检查）.
  const uint8_t base[7] = {0x01, 0x36, 0x00, 0x00, 0x0C, 0x80, 0x00};
  const uint8_t expected = Crc8::compute(base, 7);
  for (uint8_t bit = 0; bit < 56; ++bit) {
    uint8_t flipped[7];
    for (uint8_t i = 0; i < 7; ++i) flipped[i] = base[i];
    flipped[bit / 8] ^= uint8_t(1u << (bit % 8));
    if (Crc8::compute(flipped, 7) == expected) {
      std::printf("CRC8 failed to detect single-bit flip %u\n", unsigned(bit));
      return 1;
    }
  }
  std::puts("PASS CRC8 table, manual example, request/reply vectors, single-bit detection");
  return 0;
}
