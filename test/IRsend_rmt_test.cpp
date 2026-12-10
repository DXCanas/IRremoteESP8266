// Copyright 2026 David C
// Unit tests for sending via the RMT peripheral of the ESP32 family.
// These are built with ENABLE_ESP32_RMT_USAGE enabled. See the Makefile.

#include <string>
#include <vector>
#include "IRrecv.h"
#include "IRsend.h"
#include "IRutils.h"
#include "gtest/gtest.h"

#if !ENABLE_ESP32_RMT_USAGE
#error "Build these tests with ENABLE_ESP32_RMT_USAGE enabled."
#endif  // !ENABLE_ESP32_RMT_USAGE

namespace {
const uint16_t kRmtTestPin = 4;  // Unused on the host.
typedef std::vector<rmt_symbol_word_t> RmtFrame;

// Describe a frame of RMT symbols as text. e.g. "m9000s4500m560"
// A zero duration ends the frame, as it does for the RMT hardware.
std::string frameStr(const RmtFrame &frame) {
  std::string result;
  for (const rmt_symbol_word_t &symbol : frame) {
    if (!symbol.duration0) return result;
    result += (symbol.level0 ? "m" : "s") + uint64ToString(symbol.duration0);
    if (!symbol.duration1) return result;
    result += (symbol.level1 ? "m" : "s") + uint64ToString(symbol.duration1);
  }
  return result;
}

// Decode what was sent via the RMT code path, like an IR receiver would.
// i.e. All the frames joined, as a receiver can't see where one ended.
bool decodeFrames(const std::vector<RmtFrame> &frames,
                  decode_results *results) {
  static uint16_t rawbuf[kRawBuf];
  std::vector<uint32_t> durations;
  bool last_level = false;
  for (const RmtFrame &frame : frames)
    for (const rmt_symbol_word_t &symbol : frame) {
      const uint16_t duration[2] = {symbol.duration0, symbol.duration1};
      const bool level[2] = {static_cast<bool>(symbol.level0),
                             static_cast<bool>(symbol.level1)};
      for (uint8_t half = 0; half < 2 && duration[half]; half++) {
        if (!durations.empty() && level[half] == last_level)
          durations.back() += duration[half];
        else
          durations.push_back(duration[half]);
        last_level = level[half];
      }
    }
  results->decode_type = UNKNOWN;
  results->bits = 0;
  results->value = 0;
  results->address = 0;
  results->command = 0;
  results->repeat = false;
  results->overflow = durations.size() >= kRawBuf;
  results->rawbuf = rawbuf;
  results->rawlen = 1;
  rawbuf[0] = 1;  // The gap before the message.
  for (uint32_t duration : durations) {
    if (results->rawlen >= kRawBuf) break;
    rawbuf[results->rawlen++] = std::min(duration / kRawTick,
                                         static_cast<uint32_t>(UINT16_MAX));
  }
  IRrecv irrecv(kRmtTestPin);
  return irrecv.decode(results);
}

class TestRmtSend : public ::testing::Test {
 protected:
  void SetUp() override { _IRsend_rmt_unittest_frames.clear(); }
  std::vector<RmtFrame> &frames = _IRsend_rmt_unittest_frames;
};
}  // namespace

TEST_F(TestRmtSend, PacksMarksAndSpacesIntoSymbols) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.mark(100);
  irsend.space(200);
  irsend.mark(300);
  irsend.space(400);
  EXPECT_TRUE(frames.empty());  // Nothing is sent until it is flushed.
  irsend.flush();
  ASSERT_EQ(1, frames.size());
  ASSERT_EQ(2, frames[0].size());
  EXPECT_EQ("m100s200m300s400", frameStr(frames[0]));
  irsend.flush();  // Nothing more to send.
  EXPECT_EQ(1, frames.size());
}

// A message ending on a mark must keep its last mark.
// e.g. An odd length raw message, which is the normal case.
TEST_F(TestRmtSend, KeepsTheLastMarkOfAnOddLengthMessage) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  const uint16_t raw[3] = {9000, 4500, 560};
  irsend.sendRaw(raw, 3, 38);
  irsend.flush();
  ASSERT_EQ(1, frames.size());
  ASSERT_EQ(2, frames[0].size());
  EXPECT_EQ("m9000s4500m560", frameStr(frames[0]));
  EXPECT_EQ(0, frames[0][1].duration1);  // Marks the end of the message.
}

// A zero duration marks the end of an RMT transmission, so must be skipped.
TEST_F(TestRmtSend, SkipsZeroDurations) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.mark(100);
  irsend.space(0);
  irsend.mark(0);
  irsend.space(50);
  irsend.mark(10);
  irsend.flush();
  ASSERT_EQ(1, frames.size());
  EXPECT_EQ("m100s50m10", frameStr(frames[0]));
}

// A half symbol holds at most 32767us, so longer ones are split.
TEST_F(TestRmtSend, SplitsLongDurations) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.mark(10);
  irsend.space(70000);
  irsend.mark(UINT16_MAX);
  irsend.flush();
  ASSERT_EQ(1, frames.size());
  EXPECT_EQ("m10s32767s32767s4466m32767m32767m1", frameStr(frames[0]));
}

TEST_F(TestRmtSend, SentMessageDecodes) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.sendNEC(0x00FFE01F);
  irsend.flush();
  decode_results result;
  ASSERT_TRUE(decodeFrames(frames, &result));
  EXPECT_EQ(NEC, result.decode_type);
  EXPECT_EQ(kNECBits, result.bits);
  EXPECT_EQ(0x00FFE01F, result.value);
}
