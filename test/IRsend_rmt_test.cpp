// Copyright 2026 David C
// Unit tests for sending via the RMT peripheral of the ESP32 family.
// These are built with ENABLE_ESP32_RMT_USAGE enabled. See the Makefile.

#include <algorithm>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>
#include "IRrecv.h"
#include "IRsend.h"
#include "IRutils.h"
#include "IRrecv_test.h"
#include "ir_Daikin.h"
#include "ir_NEC.h"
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

// The length (uSeconds) of a frame of RMT symbols.
uint32_t frameUsecs(const RmtFrame &frame) {
  uint32_t total = 0;
  for (const rmt_symbol_word_t &symbol : frame) {
    total += symbol.duration0;
    if (!symbol.duration0) break;
    total += symbol.duration1;
    if (!symbol.duration1) break;
  }
  return total;
}

// Decode what was sent via the RMT code path, like an IR receiver would.
// i.e. All the frames joined, as a receiver can't see where one ended.
bool decodeFrames(const std::vector<RmtFrame> &frames,
                  decode_results *results) {
  const uint16_t kBufSize = 1000;
  static uint16_t rawbuf[kBufSize];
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
  results->overflow = durations.size() >= kBufSize;
  results->rawbuf = rawbuf;
  results->rawlen = 1;
  rawbuf[0] = 1;  // The gap before the message.
  for (uint32_t duration : durations) {
    if (results->rawlen >= kBufSize) break;
    rawbuf[results->rawlen++] = std::min(duration / kRawTick,
                                         static_cast<uint32_t>(UINT16_MAX));
  }
  IRrecv irrecv(kRmtTestPin, kBufSize);
  return irrecv.decode(results);
}

// Make a ready to use IRsend, & return it by value. e.g. As Tasmota does.
IRsend makeIRsend(void) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.mark(100);
  return irsend;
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
  irsend.space(70000);  // A long space also sends what's queued.
  irsend.mark(UINT16_MAX);
  irsend.flush();
  ASSERT_EQ(2, frames.size());
  EXPECT_EQ("m10s32767s32767s4466", frameStr(frames[0]));
  EXPECT_EQ("m32767m32767m1", frameStr(frames[1]));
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

// e.g. A global IRsend, as in IRsendDemo.ino, must send each message when
// it's complete, not only when it is destroyed.
TEST_F(TestRmtSend, LongLivedSenderSendsEachMessage) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  decode_results result;
  irsend.sendNEC(0x00FFE01F);
  ASSERT_EQ(1, frames.size());  // The 4.5ms header space doesn't split it.
  ASSERT_TRUE(decodeFrames({frames[0]}, &result));
  EXPECT_EQ(0x00FFE01F, result.value);
  irsend.sendNEC(0x00FF609F);
  ASSERT_EQ(2, frames.size());
  ASSERT_TRUE(decodeFrames({frames[1]}, &result));
  EXPECT_EQ(0x00FF609F, result.value);
}

// Long gaps, e.g. between the sections of a message, are sent with what's
// before them. The joined result must still be the whole message.
TEST_F(TestRmtSend, SendsLongMessagesInSections) {
  IRDaikinESP ac(kRmtTestPin);
  ac.stateReset();
  ac.setPower(true);
  ac.setTemp(24);
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.sendDaikin(ac.getRaw());
  EXPECT_LT(1, frames.size());
  decode_results result;
  ASSERT_TRUE(decodeFrames(frames, &result));
  EXPECT_EQ(DAIKIN, result.decode_type);
  EXPECT_EQ(kDaikinBits, result.bits);
  EXPECT_STATE_EQ(ac.getRaw(), result.state, kDaikinBits);
}

TEST_F(TestRmtSend, SendRawSendsWhenDone) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  const uint16_t raw[3] = {9000, 4500, 560};
  irsend.sendRaw(raw, 3, 38);
  ASSERT_EQ(1, frames.size());
  EXPECT_EQ("m9000s4500m560", frameStr(frames[0]));
}

TEST_F(TestRmtSend, DestructorSendsWhatIsLeft) {
  {
    IRsend irsend(kRmtTestPin);
    irsend.begin();
    irsend.mark(100);
    irsend.space(200);
    EXPECT_TRUE(frames.empty());
  }
  ASSERT_EQ(1, frames.size());
  EXPECT_EQ("m100s200", frameStr(frames[0]));
}

// The carrier applies to the whole transmission, so changing it must first
// send what was queued for the old one. Not changing it mustn't.
TEST_F(TestRmtSend, CarrierChangeSendsWhatIsQueued) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.enableIROut(38000);
  irsend.mark(100);
  irsend.space(200);
  irsend.enableIROut(38);  // Same frequency, just in kHz.
  EXPECT_TRUE(frames.empty());
  irsend.enableIROut(38000, 33);  // A new duty cycle.
  ASSERT_EQ(1, frames.size());
  irsend.mark(300);
  irsend.enableIROut(40000, 33);  // A new frequency.
  ASSERT_EQ(2, frames.size());
  EXPECT_EQ("m300", frameStr(frames[1]));
}

TEST_F(TestRmtSend, CalibrateDoesNothing) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  EXPECT_EQ(0, irsend.calibrate());
  irsend.flush();
  EXPECT_TRUE(frames.empty());
}

// Messages that end with a short gap must still be sent when complete.
TEST_F(TestRmtSend, ShortGapMessageIsSentWhenComplete) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  const uint8_t state[kArgoStateLength] = {
      0xAC, 0xF5, 0x00, 0x24, 0x02, 0x00, 0x00, 0x00, 0x00, 0xAC, 0xD6, 0x01};
  irsend.sendArgo(state);  // Ends with a 900us space.
  ASSERT_EQ(1, frames.size());
  decode_results result;
  ASSERT_TRUE(decodeFrames(frames, &result));
  EXPECT_EQ(ARGO, result.decode_type);
}

// Protocols with a minimum message length pad the gap after each message to
// reach it. With RMT, the signal is queued rather than sent as it's made, so
// that has to be judged by the length of the signal, not by the clock.
TEST_F(TestRmtSend, MessagesHaveTheirMinimumLength) {
  IRsend irsend(kRmtTestPin);
  irsend.begin();
  irsend.sendNEC(0x00FFE01F);
  ASSERT_EQ(1, frames.size());
  EXPECT_EQ(kNecMinCommandLength, frameUsecs(frames[0]));

  frames.clear();
  irsend.sendRC5(0x175, kRC5Bits, 1);  // A message & a repeat.
  ASSERT_EQ(2, frames.size());
  EXPECT_EQ(113778, frameUsecs(frames[0]));  // kRc5MinCommandLength
  EXPECT_EQ(113778, frameUsecs(frames[1]));
}

// Only one IRsend may own an RMT channel, so it mustn't be copied, but can be
// moved, leaving the moved-from IRsend with nothing to send or release.
TEST_F(TestRmtSend, MovesButDoesNotCopy) {
  EXPECT_FALSE(std::is_copy_constructible<IRsend>::value);
  EXPECT_FALSE(std::is_copy_assignable<IRsend>::value);
  EXPECT_TRUE(std::is_move_constructible<IRsend>::value);
  {
    IRsend first(kRmtTestPin);
    first.begin();
    first.mark(100);
    IRsend second(std::move(first));
    first.flush();  // Has nothing left to send.
    EXPECT_TRUE(frames.empty());
    second.space(200);
    second.flush();
    ASSERT_EQ(1, frames.size());
    EXPECT_EQ("m100s200", frameStr(frames[0]));
  }
  EXPECT_EQ(1, frames.size());  // Neither sent anything when destroyed.

  frames.clear();
  {
    IRsend irsend = makeIRsend();
    irsend.space(200);
  }
  ASSERT_EQ(1, frames.size());
  EXPECT_EQ("m100s200", frameStr(frames[0]));
}

// rmtReady(), rmtError() & rmtErrorCall() let a framework that compiles out
// ESP-IDF's logging (e.g. Tasmota) see that RMT isn't working. On the host
// there is no RMT channel, so a sender never becomes ready & has no error.
TEST_F(TestRmtSend, ReportsReadinessAndErrors) {
  IRsend irsend(kRmtTestPin);
  EXPECT_FALSE(irsend.rmtReady());  // Not before begin().
  EXPECT_EQ(0, irsend.rmtError());
  EXPECT_EQ(NULL, irsend.rmtErrorCall());
  irsend.begin();
  EXPECT_EQ(0, irsend.rmtError());  // Nothing has failed.
  EXPECT_EQ(NULL, irsend.rmtErrorCall());
  IRsend moved(std::move(irsend));
  EXPECT_FALSE(irsend.rmtReady());  // The moved-from sender owns nothing.
  EXPECT_EQ(0, irsend.rmtError());
  EXPECT_EQ(NULL, irsend.rmtErrorCall());
}
