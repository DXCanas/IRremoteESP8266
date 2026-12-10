// Copyright 2026 David C
// Unit tests for receiving via the RMT peripheral of the ESP32 family.
// These are built with ENABLE_ESP32_RMT_RECV enabled. See the Makefile.

#include <vector>
#include "IRrecv.h"
#include "IRrecv_test.h"
#include "IRsend.h"
#include "IRutils.h"
#include "ir_Daikin.h"
#include "gtest/gtest.h"

#if !ENABLE_ESP32_RMT_RECV || !ENABLE_ESP32_RMT_USAGE
#error "Build these tests with ENABLE_ESP32_RMT_RECV & _USAGE enabled."
#endif  // !ENABLE_ESP32_RMT_RECV || !ENABLE_ESP32_RMT_USAGE

namespace {
const uint16_t kRmtTestPin = 4;  // Unused on the host.

// An RMT symbol, in its 32 bit form.
uint32_t symbol(const uint16_t duration0, const bool level0,
                const uint16_t duration1, const bool level1) {
  return duration0 | (level0 << 15) | (duration1 << 16) |
      (static_cast<uint32_t>(level1) << 31);
}

// What the RMT peripheral receives from an IR receiver module (whose output
// is low for a mark) for a message: the durations in kRawTick units,
// starting with a mark, followed by the end marker.
std::vector<uint32_t> received(const std::vector<uint32_t> &usecs) {
  std::vector<uint32_t> symbols;
  for (size_t i = 0; i < usecs.size(); i += 2) {
    const uint16_t mark = usecs[i] / kRawTick;
    const uint16_t space = (i + 1 < usecs.size()) ? usecs[i + 1] / kRawTick
                                                  : 0;
    symbols.push_back(symbol(mark, 0, space, 1));
  }
  if (usecs.size() % 2 == 0) symbols.push_back(symbol(0, 1, 0, 1));
  return symbols;
}

// The marks & spaces sent via the RMT send path, as a receiver would see
// them. i.e. Joined up, without the final gap.
std::vector<uint32_t> sentUsecs(void) {
  std::vector<uint32_t> usecs;
  bool last_level = false;
  for (const std::vector<rmt_symbol_word_t> &frame :
       _IRsend_rmt_unittest_frames)
    for (const rmt_symbol_word_t &sym : frame) {
      const uint16_t duration[2] = {sym.duration0, sym.duration1};
      const bool level[2] = {static_cast<bool>(sym.level0),
                             static_cast<bool>(sym.level1)};
      for (uint8_t half = 0; half < 2 && duration[half]; half++) {
        if (!usecs.empty() && level[half] == last_level)
          usecs.back() += duration[half];
        else
          usecs.push_back(duration[half]);
        last_level = level[half];
      }
    }
  if (!last_level) usecs.pop_back();  // The final gap.
  return usecs;
}

// Convert received RMT symbols & decode them, as IRrecv would.
bool decodeReceived(const std::vector<uint32_t> &symbols,
                    decode_results *results) {
  const uint16_t kBufSize = 1024;  // As Tasmota uses.
  static uint16_t rawbuf[kBufSize];
  bool overflow = false;
  results->rawbuf = rawbuf;
  results->rawlen = rmtRxSymbolsToRawbuf(symbols.data(), symbols.size(),
                                         rawbuf, kBufSize, &overflow);
  results->overflow = overflow;
  IRrecv irrecv(kRmtTestPin, kBufSize);
  return irrecv.decode(results);
}
}  // namespace

TEST(TestRmtRecv, ConvertsLikeTheGpioInterrupt) {
  // rawbuf[0] is 1, as gpio_intr() records for the first edge. Then each
  // mark & space, in kRawTick units, without the gap after the last mark.
  const std::vector<uint32_t> symbols = {
      symbol(100, 0, 200, 1), symbol(300, 0, 0, 1)};
  uint16_t rawbuf[10];
  bool overflow = true;
  EXPECT_EQ(4, rmtRxSymbolsToRawbuf(symbols.data(), symbols.size(), rawbuf,
                                    10, &overflow));
  EXPECT_FALSE(overflow);
  EXPECT_EQ(1, rawbuf[0]);
  EXPECT_EQ(100, rawbuf[1]);
  EXPECT_EQ(200, rawbuf[2]);
  EXPECT_EQ(300, rawbuf[3]);
}

TEST(TestRmtRecv, StopsAtTheEndMarker) {
  const std::vector<uint32_t> symbols = {
      symbol(100, 0, 200, 1), symbol(300, 0, 0, 1), symbol(400, 0, 500, 1)};
  uint16_t rawbuf[10];
  bool overflow;
  EXPECT_EQ(4, rmtRxSymbolsToRawbuf(symbols.data(), symbols.size(), rawbuf,
                                    10, &overflow));
  EXPECT_FALSE(overflow);
  EXPECT_EQ(300, rawbuf[3]);
}

// If the hardware records how long the line was idle before the end, it's
// not part of the message.
TEST(TestRmtRecv, DropsTheFinalIdlePeriod) {
  const std::vector<uint32_t> symbols = {
      symbol(100, 0, 200, 1), symbol(300, 0, 25000, 1)};
  uint16_t rawbuf[10];
  bool overflow;
  EXPECT_EQ(4, rmtRxSymbolsToRawbuf(symbols.data(), symbols.size(), rawbuf,
                                    10, &overflow));
  EXPECT_EQ(300, rawbuf[3]);
}

// e.g. Where a glitch was filtered out, or a level outlasted one half.
TEST(TestRmtRecv, JoinsHalvesOfTheSameLevel) {
  const std::vector<uint32_t> symbols = {
      symbol(100, 0, 50, 0), symbol(200, 1, 300, 0), symbol(0, 1, 0, 1)};
  uint16_t rawbuf[10];
  bool overflow;
  EXPECT_EQ(4, rmtRxSymbolsToRawbuf(symbols.data(), symbols.size(), rawbuf,
                                    10, &overflow));
  EXPECT_EQ(150, rawbuf[1]);
  EXPECT_EQ(200, rawbuf[2]);
  EXPECT_EQ(300, rawbuf[3]);
}

TEST(TestRmtRecv, Overflow) {
  const std::vector<uint32_t> symbols = {
      symbol(100, 0, 200, 1), symbol(300, 0, 400, 1), symbol(500, 0, 0, 1)};
  uint16_t rawbuf[4];
  bool overflow = false;
  EXPECT_EQ(4, rmtRxSymbolsToRawbuf(symbols.data(), symbols.size(), rawbuf,
                                    4, &overflow));
  EXPECT_TRUE(overflow);
  // A message that exactly fills the buffer leaves decode() no room for the
  // entry it adds, so that's an overflow too.
  const std::vector<uint32_t> exact = {symbol(100, 0, 200, 1),
                                       symbol(300, 0, 0, 1)};
  overflow = false;
  EXPECT_EQ(4, rmtRxSymbolsToRawbuf(exact.data(), exact.size(), rawbuf, 4,
                                    &overflow));
  EXPECT_TRUE(overflow);
}

TEST(TestRmtRecv, NothingReceived) {
  uint16_t rawbuf[4];
  bool overflow = true;
  EXPECT_EQ(0, rmtRxSymbolsToRawbuf(NULL, 0, rawbuf, 4, &overflow));
  EXPECT_FALSE(overflow);
}

TEST(TestRmtRecv, ReceivedMessageDecodes) {
  _IRsend_rmt_unittest_frames.clear();
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.sendNEC(0x00FFE01F);
  decode_results result;
  ASSERT_TRUE(decodeReceived(received(sentUsecs()), &result));
  EXPECT_EQ(NEC, result.decode_type);
  EXPECT_EQ(0x00FFE01F, result.value);
}

TEST(TestRmtRecv, ReceivedLongMessageDecodes) {
  _IRsend_rmt_unittest_frames.clear();
  IRDaikinESP ac(kRmtTestPin);
  ac.stateReset();
  ac.setPower(true);
  ac.setTemp(21);
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.sendDaikin(ac.getRaw());
  decode_results result;
  ASSERT_TRUE(decodeReceived(received(sentUsecs()), &result));
  EXPECT_FALSE(result.overflow);
  EXPECT_EQ(DAIKIN, result.decode_type);
  EXPECT_STATE_EQ(ac.getRaw(), result.state, kDaikinBits);
}

// The Coredy/Eufy robot vacuum's AUTO command: sent, received & decoded.
TEST(TestRmtRecv, ReceivedEufyDecodes) {
  _IRsend_rmt_unittest_frames.clear();
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.sendEufy(0x68A0000008, kEufyBits, 1);  // A message & a repeat.
  EXPECT_EQ(2, _IRsend_rmt_unittest_frames.size());  // Split at the gap.
  decode_results result;
  ASSERT_TRUE(decodeReceived(received(sentUsecs()), &result));
  EXPECT_EQ(EUFY, result.decode_type);
  EXPECT_EQ(kEufyBits, result.bits);
  EXPECT_EQ(0x68A0000008, result.value);
}

// rmtReady(), rmtError() & rmtErrorCall() let a framework that compiles out
// ESP-IDF's logging (e.g. Tasmota) see that RMT receiving isn't working. The
// host has no RMT, so a receiver is never ready & has no error.
TEST(TestRmtRecv, ReportsReadinessAndErrors) {
  IRrecv irrecv(4);
  EXPECT_FALSE(irrecv.rmtReady());
  EXPECT_EQ(0, irrecv.rmtError());
  EXPECT_EQ(NULL, irrecv.rmtErrorCall());
}
