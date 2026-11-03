#ifndef AIS_DEMO_FORMAT_H
#define AIS_DEMO_FORMAT_H

#include <stdint.h>
#include <string.h>

// AISDEMO1/2: little-endian 48-byte header; 8-byte record header and packed
// MSB-first AIS payload. No MCU struct layout is used on disk.
struct AisDemoRecord {
  uint32_t atMs;
  uint16_t bitCount;
  uint8_t channel;
  uint8_t kind; // 0=AIS, 1=own NMEA (v2 only)
  uint8_t payload[80];
};

template<class FileT> class AisDemoReader {
 public:
  explicit AisDemoReader(FileT &file) : file_(file), error_("not checked") {}
  uint32_t loopMs;
  uint32_t frameCount;
  char name[24];

  const char *error() const { return error_; }
  bool atEnd() const { return framesLeft_ == 0; }

  bool validate() {
    uint8_t header[48];
    if (!file_.seekSet(0) || file_.read(header, sizeof(header)) != sizeof(header))
      return fail("short header");
    if (memcmp(header, "AISDEMO1", 8) == 0) version_ = 1;
    else if (memcmp(header, "AISDEMO2", 8) == 0) version_ = 2;
    else return fail("bad format");
    loopMs = le32(header + 8);
    frameCount = le32(header + 12);
    bodyBytes_ = le32(header + 16);
    expectedCrc_ = le32(header + 20);
    memcpy(name, header + 24, 24);
    name[23] = 0;
    if (!loopMs || loopMs > 86400000UL || !frameCount ||
        file_.fileSize() < 48 || file_.fileSize() - 48 != bodyBytes_ ||
        frameCount > bodyBytes_ / 13) return fail("bad header");
    if (!rewind()) return false;
    AisDemoRecord record;
    while (!atEnd()) {
      if (!next(record)) return false;
    }
    return rewind();
  }

  bool rewind() {
    if (!file_.seekSet(48)) return fail("seek failed");
    framesLeft_ = frameCount;
    bytesLeft_ = bodyBytes_;
    crc_ = 0xFFFFFFFFUL;
    previousMs_ = 0;
    error_ = "OK";
    return true;
  }

  bool next(AisDemoRecord &record) {
    uint8_t header[8];
    if (atEnd()) return fail("past end");
    if (!readBody(header, sizeof(header))) return false;
    record.atMs = le32(header);
    record.bitCount = (uint16_t)header[4] | ((uint16_t)header[5] << 8);
    record.channel = header[6];
    record.kind = header[7];
    if (record.atMs < previousMs_ || record.atMs >= loopMs || (record.bitCount & 7))
      return fail("bad record");
    if (record.kind == 0) {
      if (record.bitCount < 40 || record.bitCount > 600 ||
          (record.channel != 'A' && record.channel != 'B')) return fail("bad AIS");
    } else if (record.kind == 1 && version_ == 2) {
      if (record.bitCount < 64 || record.bitCount > 640 || record.channel != '-')
        return fail("bad own NMEA");
    } else return fail("bad record kind");
    if (!readBody(record.payload, record.bitCount / 8)) return false;
    if (record.kind == 1 && !validNmea(record.payload, record.bitCount / 8))
      return fail("own NMEA checksum");
    previousMs_ = record.atMs;
    --framesLeft_;
    if (!framesLeft_ && (bytesLeft_ || ~crc_ != expectedCrc_))
      return fail("CRC/size error");
    return true;
  }

 private:
  uint8_t version_;
  FileT &file_;
  const char *error_;
  uint32_t bodyBytes_, expectedCrc_, framesLeft_, bytesLeft_, crc_, previousMs_;
  static int hex(uint8_t c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  }
  static bool validNmea(const uint8_t *p, uint16_t n) {
    if (n < 10 || (memcmp(p, "$GPRMC,", 7) && memcmp(p, "$GPGGA,", 7) &&
                   memcmp(p, "$GPHDT,", 7)) || p[n - 3] != '*') return false;
    uint8_t checksum = 0;
    for (uint16_t i = 1; i < n - 3; ++i) {
      if (p[i] < 32 || p[i] > 126 || p[i] == '*' || p[i] == '$') return false;
      checksum ^= p[i];
    }
    int high = hex(p[n - 2]), low = hex(p[n - 1]);
    return high >= 0 && low >= 0 && checksum == (uint8_t)(high * 16 + low);
  }
  static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
  }
  bool fail(const char *message) { error_ = message; return false; }
  bool readBody(uint8_t *buffer, uint16_t count) {
    if (count > bytesLeft_ || file_.read(buffer, count) != count)
      return fail("read failed");
    bytesLeft_ -= count;
    for (uint16_t i = 0; i < count; ++i) {
      crc_ ^= buffer[i];
      for (uint8_t bit = 0; bit < 8; ++bit)
        crc_ = (crc_ >> 1) ^ ((crc_ & 1) ? 0xEDB88320UL : 0);
    }
    return true;
  }
};
#endif
