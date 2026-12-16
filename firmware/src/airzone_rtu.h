#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace AirzoneRtu {

constexpr size_t MAX_FRAME = 256;

inline uint16_t readU16(const uint8_t *p) {
  return (uint16_t(p[0]) << 8) | p[1];
}

inline uint16_t crc16(const uint8_t *data, size_t size) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < size; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
  }
  return crc;
}

inline bool validCrc(const uint8_t *data, size_t size) {
  return size >= 4 && crc16(data, size - 2) ==
      (data[size - 2] | (uint16_t(data[size - 1]) << 8));
}

struct Read {
  uint8_t address;
  uint16_t start;
  uint16_t count;
};

inline bool readRequest(const uint8_t *data, size_t size) {
  if (size != 8 || (data[1] != 3 && data[1] != 4)) return false;
  const uint16_t count = readU16(data + 4);
  return count >= 1 && count <= 125 && uint32_t(readU16(data + 2)) + count <= 0x10000;
}

inline bool readResponse(const uint8_t *data, size_t size, const Read &request) {
  return request.address && size == size_t(5 + 2 * request.count) &&
      data[0] == request.address && data[1] == 3 && data[2] == 2 * request.count;
}

// Recognize wire lengths even when a UART read contains multiple Modbus frames.
inline size_t frameLength(const uint8_t *data, size_t available) {
  if (available < 5) return 0;
  auto hasCrc = [=](size_t size) {
    return size <= available && validCrc(data, size);
  };
  size_t size = 0;
  switch (data[1]) {
    case 3: case 4:
      if (available >= 8 && readRequest(data, 8) && hasCrc(8)) return 8;
      if (data[2] >= 2 && data[2] <= 250 && data[2] % 2 == 0) size = 5 + data[2];
      break;
    case 6:
      size = 8;
      break;
    case 8:
      if (available < 6) return 0;
      // Airzone identification carries a byte count after subfunction 0x0003.
      if (readU16(data + 2) != 3) {
        size = 8;
        break;
      }
      size = 8 + readU16(data + 4);
      if (size > MAX_FRAME) return 0;
      if (hasCrc(size)) return size;
      // Some Airzone diagnostics pad odd payloads to a whole register before the CRC.
      if (size & 1) size++;
      else return 0;
      break;
    case 16:
      if (hasCrc(8)) return 8;
      if (available >= 7 && data[6] <= 246 &&
          data[6] >= 2 && data[6] == 2 * readU16(data + 4)) size = 9 + data[6];
      break;
    case 22:
      size = 10;
      break;
    default:
      if (data[1] & 0x80) size = 5;
      break;
  }
  return size && size <= MAX_FRAME && hasCrc(size) ? size : 0;
}

// The caller has already checked the frame CRC and length.
inline bool matchesResponse(const uint8_t *data, size_t size,
                            const uint8_t *tx, size_t txSize) {
  if (data[0] != tx[0]) return false;
  if (size == 5 && data[1] == (tx[1] | 0x80)) return true;
  if (data[1] != tx[1]) return false;
  switch (tx[1]) {
    case 3:
      return readResponse(data, size, {tx[0], readU16(tx + 2), readU16(tx + 4)});
    case 6: case 8:
      return size == txSize + 2 && memcmp(data, tx, txSize) == 0;
    case 16:
      return size == 8 && memcmp(data, tx, 6) == 0;
    case 22:
      return size == 10 && readU16(data + 2) == readU16(tx + 2) &&
          (memcmp(data, tx, txSize) == 0 ||
           (readU16(data + 4) == 0 && readU16(data + 6) == readU16(tx + 4)));
    default:
      return false;
  }
}

}
