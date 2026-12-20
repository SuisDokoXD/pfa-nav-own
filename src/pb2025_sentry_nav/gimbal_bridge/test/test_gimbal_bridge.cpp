#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "gimbal_bridge/bridge_logic.hpp"
#include "gimbal_bridge/sp_protocol.hpp"

namespace
{

using gimbal_bridge::BridgeCommandState;
using gimbal_bridge::buildSafeStopFrame;
using gimbal_bridge::buildSafeTxFrame;
using gimbal_bridge::checkRx;
using gimbal_bridge::computeNextPollWaitUs;
using gimbal_bridge::crc16;
using gimbal_bridge::EventTxConfig;
using gimbal_bridge::EventTxState;
using gimbal_bridge::extractValidRxFrames;
using gimbal_bridge::finalizeTx;
using gimbal_bridge::GimbalToVision;
using gimbal_bridge::LIFTER_BOTTOM;
using gimbal_bridge::LIFTER_MIDDLE;
using gimbal_bridge::LIFTER_NO_CHANGE;
using gimbal_bridge::LIFTER_TOP;
using gimbal_bridge::LifterFilterConfig;
using gimbal_bridge::LifterTransformableFilter;
using gimbal_bridge::markTxSent;
using gimbal_bridge::sanitizeModeByte;
using gimbal_bridge::sanitizeTransformStateCenti;
using gimbal_bridge::shouldSendTxNow;
using gimbal_bridge::TxSafetyConfig;
using gimbal_bridge::VisionToGimbal;

GimbalToVision makeValidRxFrame(uint8_t seq, uint8_t lifter_pos, float rel_yaw)
{
  GimbalToVision f;
  f.head[0] = 'S';
  f.head[1] = 'P';
  f.mode = 1U;
  f.q[0] = 1.0F;
  f.lifter_current_pos = lifter_pos;
  f.is_transformable = 1U;
  f.tunnel_yaw_aligned = 1U;
  f.transform_state = 50.0F;
  f.gimbal_rel_yaw_rad = rel_yaw;
  f.flags = 0x01U;
  f.ack_cmd_seq = seq;
  f.crc16 = crc16(reinterpret_cast<const uint8_t *>(&f), sizeof(f) - sizeof(f.crc16));
  return f;
}

void appendFrameBytes(std::vector<uint8_t> & buf, const GimbalToVision & f)
{
  const auto * raw = reinterpret_cast<const uint8_t *>(&f);
  buf.insert(buf.end(), raw, raw + sizeof(f));
}

TEST(GimbalBridgeTest, ProtocolCrcRoundTripAndCorruptionDetection)
{
  VisionToGimbal tx;
  tx.vx = 1.25F;
  tx.vy = -0.5F;
  tx.vw = 3.14F;
  tx.desire_lifter_pos = LIFTER_BOTTOM;
  tx.tunnel_align_active = 1U;
  tx.tunnel_align_angle_deg = -45.0F;
  tx.cmd_seq = 42U;
  finalizeTx(tx);

  const uint16_t expected =
    crc16(reinterpret_cast<const uint8_t *>(&tx), sizeof(tx) - sizeof(tx.crc16));
  EXPECT_EQ(tx.crc16, expected);

  GimbalToVision rx = makeValidRxFrame(7U, LIFTER_BOTTOM, 0.75F);
  EXPECT_TRUE(checkRx(rx));

  // Flip a payload bit -> CRC must reject.
  rx.flags ^= 0x04U;
  EXPECT_FALSE(checkRx(rx));
}

TEST(GimbalBridgeTest, ExtractRxHandlesNoiseFalseHeaderStickyAndSplitFrames)
{
  const GimbalToVision f1 = makeValidRxFrame(10U, LIFTER_TOP, 0.25F);
  const GimbalToVision f2 = makeValidRxFrame(11U, LIFTER_BOTTOM, -1.10F);

  std::vector<uint8_t> stream;
  // Leading garbage containing a fake "SP" sync header.
  stream.push_back(0x00U);
  stream.push_back('S');
  stream.push_back('P');
  stream.push_back(0xAAU);
  stream.push_back(0x55U);

  // Full frame 1 + first half of frame 2 (split across read calls).
  appendFrameBytes(stream, f1);
  const auto * f2_raw = reinterpret_cast<const uint8_t *>(&f2);
  const std::size_t split = 40U;
  stream.insert(stream.end(), f2_raw, f2_raw + split);

  std::vector<GimbalToVision> parsed;
  EXPECT_EQ(extractValidRxFrames(stream, parsed), 1U);
  ASSERT_EQ(parsed.size(), 1U);
  EXPECT_EQ(parsed[0].ack_cmd_seq, 10U);
  EXPECT_EQ(parsed[0].lifter_current_pos, LIFTER_TOP);
  EXPECT_FLOAT_EQ(parsed[0].gimbal_rel_yaw_rad, 0.25F);
  // Partial tail bytes of frame 2 must remain preserved in accumulator.
  EXPECT_EQ(stream.size(), split);

  // Deliver remaining bytes of frame 2 + a third sticky frame back-to-back.
  const GimbalToVision f3 = makeValidRxFrame(12U, LIFTER_BOTTOM, 2.0F);
  stream.insert(stream.end(), f2_raw + split, f2_raw + sizeof(f2));
  appendFrameBytes(stream, f3);

  parsed.clear();
  EXPECT_EQ(extractValidRxFrames(stream, parsed), 2U);
  ASSERT_EQ(parsed.size(), 2U);
  EXPECT_EQ(parsed[0].ack_cmd_seq, 11U);
  EXPECT_FLOAT_EQ(parsed[0].gimbal_rel_yaw_rad, -1.10F);
  EXPECT_EQ(parsed[1].ack_cmd_seq, 12U);
  EXPECT_FLOAT_EQ(parsed[1].gimbal_rel_yaw_rad, 2.0F);
  EXPECT_TRUE(stream.empty());
}

TEST(GimbalBridgeTest, ExtractRxBacklogCapPreservesTrailingSplitFrame)
{
  // Fill accumulator with garbage larger than cap, followed by partial valid frame.
  const GimbalToVision f = makeValidRxFrame(99U, LIFTER_BOTTOM, 0.5F);
  const auto * f_raw = reinterpret_cast<const uint8_t *>(&f);
  std::vector<uint8_t> stream(512U, 0xFFU);
  stream.insert(stream.end(), f_raw, f_raw + 50U);

  std::vector<GimbalToVision> parsed;
  EXPECT_EQ(extractValidRxFrames(stream, parsed, 256U), 0U);
  EXPECT_LE(stream.size(), sizeof(GimbalToVision) - 1U);

  // Appending the rest of the split frame must still decode cleanly!
  stream.insert(stream.end(), f_raw + 50U, f_raw + sizeof(f));
  EXPECT_EQ(extractValidRxFrames(stream, parsed, 256U), 1U);
  ASSERT_EQ(parsed.size(), 1U);
  EXPECT_EQ(parsed[0].ack_cmd_seq, 99U);
}

TEST(GimbalBridgeTest, TxSafetyAppliesVelocityAndTunnelAlignTimeouts)
{
  BridgeCommandState st;
  st.vx = 1.0F;
  st.vy = 0.5F;
  st.vw = 2.0F;
  st.has_cmd_vel = true;
  st.cmd_vel_age_sec = 0.2;
  st.align_active = 1U;
  st.align_angle_deg = 30.0F;
  st.has_align = true;
  st.align_age_sec = 0.3;
  st.lifter_cmd = LIFTER_BOTTOM;

  TxSafetyConfig cfg;
  cfg.cmd_vel_timeout_sec = 0.5;
  cfg.tunnel_align_timeout_sec = 1.0;

  // Fresh commands pass through intact.
  const VisionToGimbal fresh = buildSafeTxFrame(st, cfg, 1U);
  EXPECT_FLOAT_EQ(fresh.vx, 1.0F);
  EXPECT_FLOAT_EQ(fresh.vy, 0.5F);
  EXPECT_FLOAT_EQ(fresh.vw, 2.0F);
  EXPECT_EQ(fresh.tunnel_align_active, 1U);
  EXPECT_FLOAT_EQ(fresh.tunnel_align_angle_deg, 30.0F);
  EXPECT_EQ(fresh.desire_lifter_pos, LIFTER_BOTTOM);

  // Stale cmd_vel zeroes velocity while fresh tunnel_align stays active.
  st.cmd_vel_age_sec = 0.6;
  const VisionToGimbal vel_stale = buildSafeTxFrame(st, cfg, 2U);
  EXPECT_FLOAT_EQ(vel_stale.vx, 0.0F);
  EXPECT_FLOAT_EQ(vel_stale.vy, 0.0F);
  EXPECT_FLOAT_EQ(vel_stale.vw, 0.0F);
  EXPECT_EQ(vel_stale.tunnel_align_active, 1U);
  EXPECT_EQ(vel_stale.desire_lifter_pos, LIFTER_BOTTOM);

  // Stale tunnel_align clears align_active + angle without raising lifter blindly.
  st.align_age_sec = 1.2;
  const VisionToGimbal both_stale = buildSafeTxFrame(st, cfg, 3U);
  EXPECT_EQ(both_stale.tunnel_align_active, 0U);
  EXPECT_FLOAT_EQ(both_stale.tunnel_align_angle_deg, 0.0F);
  EXPECT_EQ(both_stale.desire_lifter_pos, LIFTER_BOTTOM);

  // Negative/zero timeout disables timeout (for manual --once bench tests).
  cfg.cmd_vel_timeout_sec = 0.0;
  cfg.tunnel_align_timeout_sec = 0.0;
  const VisionToGimbal no_timeout = buildSafeTxFrame(st, cfg, 4U);
  EXPECT_FLOAT_EQ(no_timeout.vx, 1.0F);
  EXPECT_EQ(no_timeout.tunnel_align_active, 1U);
}

TEST(GimbalBridgeTest, TxSafetySanitizesNaNInfEnableAndReconnectReset)
{
  const float nan_f = std::numeric_limits<float>::quiet_NaN();
  const float inf_f = std::numeric_limits<float>::infinity();

  BridgeCommandState st;
  st.vx = nan_f;
  st.vy = 0.4F;
  st.vw = 1.0F;
  st.yaw = inf_f;
  st.pitch = -nan_f;
  st.mode = 2U;
  st.enable = false;
  st.align_active = 1U;
  st.align_angle_deg = nan_f;
  st.lifter_cmd = LIFTER_BOTTOM;

  const VisionToGimbal sanitized = buildSafeTxFrame(st, TxSafetyConfig{}, 5U);
  EXPECT_EQ(sanitized.mode, 0U);
  EXPECT_FLOAT_EQ(sanitized.yaw, 0.0F);
  EXPECT_FLOAT_EQ(sanitized.pitch, 0.0F);
  EXPECT_FLOAT_EQ(sanitized.vx, 0.0F);
  EXPECT_FLOAT_EQ(sanitized.vy, 0.0F);
  EXPECT_FLOAT_EQ(sanitized.vw, 0.0F);
  EXPECT_EQ(sanitized.tunnel_align_active, 0U);
  EXPECT_FLOAT_EQ(sanitized.tunnel_align_angle_deg, 0.0F);

  // Reconnect reset clears motion & alignment and holds physical lifter via LIFTER_NO_CHANGE.
  st.vx = 1.2F;
  st.align_active = 1U;
  st.align_angle_deg = 45.0F;
  st.lifter_cmd = LIFTER_TOP;
  st.resetForReconnect(0U);
  const VisionToGimbal post_reconn = buildSafeTxFrame(st, TxSafetyConfig{}, 6U);
  EXPECT_FLOAT_EQ(post_reconn.vx, 0.0F);
  EXPECT_EQ(post_reconn.tunnel_align_active, 0U);
  EXPECT_EQ(post_reconn.desire_lifter_pos, LIFTER_NO_CHANGE);

  // Safe stop frame matches safe contract & valid CRC.
  const VisionToGimbal stop = buildSafeStopFrame(7U);
  EXPECT_EQ(stop.mode, 0U);
  EXPECT_FLOAT_EQ(stop.vx, 0.0F);
  EXPECT_EQ(stop.tunnel_align_active, 0U);
  EXPECT_EQ(stop.desire_lifter_pos, LIFTER_NO_CHANGE);
  EXPECT_EQ(
    stop.crc16,
    crc16(reinterpret_cast<const uint8_t *>(&stop), sizeof(stop) - sizeof(stop.crc16)));

  EXPECT_EQ(sanitizeModeByte(nan_f, 0U), 0U);
  EXPECT_EQ(sanitizeModeByte(-5.0, 0U), 0U);
  EXPECT_EQ(sanitizeModeByte(300.0, 0U), 255U);
  EXPECT_EQ(sanitizeTransformStateCenti(nan_f), 0);
  EXPECT_EQ(sanitizeTransformStateCenti(75.5F), 7550);
}

TEST(GimbalBridgeTest, LifterFilterSuppressesVibrationChatterAndPassesRealLifts)
{
  LifterTransformableFilter filt;
  // Initial settled state at BOTTOM (pct=6.8%).
  EXPECT_TRUE(filt.update(1.00, LIFTER_BOTTOM, true, 6.8F));

  // Rapid 20ms..250ms vibration chatter with +-2% bounce must stay filtered=true.
  for (int i = 1; i <= 24; ++i) {
    const double t = 1.00 + i * 0.01;  // up to 240 ms < 300 ms
    const float pct = 6.8F + ((i % 2 == 0) ? 1.5F : -0.5F);
    EXPECT_TRUE(filt.update(t, LIFTER_BOTTOM, false, pct)) << "Chatter leaked at i=" << i;
  }
  // Brief return to raw=true resets debounce timer.
  EXPECT_TRUE(filt.update(1.25, LIFTER_BOTTOM, true, 7.0F));
  EXPECT_TRUE(filt.update(1.40, LIFTER_BOTTOM, false, 9.5F));
  EXPECT_TRUE(filt.update(1.45, LIFTER_BOTTOM, true, 7.2F));

  // Real lift starts: pct moves >= 6% from settled (7.2 -> 14.0%) -> IMMEDIATE false (zero lag)!
  EXPECT_FALSE(filt.update(1.50, LIFTER_BOTTOM, false, 14.0F));
  EXPECT_FALSE(filt.update(1.60, LIFTER_MIDDLE, false, 45.0F));
  EXPECT_FALSE(filt.update(1.80, LIFTER_TOP, false, 82.0F));

  // Single 10ms raw=true glitch mid-settle (< 50 ms settle_confirm_sec) must stay false.
  EXPECT_FALSE(filt.update(1.85, LIFTER_TOP, true, 84.0F));
  EXPECT_FALSE(filt.update(1.87, LIFTER_TOP, false, 83.5F));

  // Continuous raw=true for >= 50 ms cleanly settles to true.
  EXPECT_FALSE(filt.update(1.90, LIFTER_TOP, true, 84.5F));
  EXPECT_FALSE(filt.update(1.94, LIFTER_TOP, true, 84.6F));
  EXPECT_TRUE(filt.update(1.96, LIFTER_TOP, true, 84.7F));

  // Immediate false on posture enum change even if pct delta is small.
  EXPECT_FALSE(filt.update(2.00, LIFTER_MIDDLE, false, 82.0F));
}

TEST(GimbalBridgeTest, LifterFilterUnfreezesWhenStowedStationaryAndSupportsDisable)
{
  LifterTransformableFilter filt;
  // Robot boots stowed/RC-off: MCU reports raw_xfm=0 continuously at pct=7.39%.
  EXPECT_FALSE(filt.update(10.0, LIFTER_BOTTOM, false, 7.39F));
  EXPECT_FALSE(filt.update(11.5, LIFTER_BOTTOM, false, 7.45F));
  // After 2.0 s stationary within +-2%, auto-unfreezes to true so perception never locks up.
  EXPECT_TRUE(filt.update(12.1, LIFTER_BOTTOM, false, 7.40F));

  // Regression (2026-12-15 tunnel_v2_verify t+173..199s): staying parked with raw_xfm=0 for 30 s
  // must NEVER oscillate in a 2.0s/0.3s sawtooth!
  for (int i = 1; i <= 3000; ++i) {
    const double t = 12.1 + i * 0.01;
    const float pct = 7.40F + ((i % 2 == 0) ? 0.3F : -0.3F);
    EXPECT_TRUE(filt.update(t, LIFTER_BOTTOM, false, pct))
      << "Stationary unfreeze sawtooth re-froze at i=" << i;
  }

  // Genuine lift motion while stationary-unfrozen must STILL drop to false with zero lag.
  EXPECT_FALSE(filt.update(42.11, LIFTER_BOTTOM, false, 15.0F));
  EXPECT_FALSE(filt.update(42.20, LIFTER_MIDDLE, false, 48.0F));
  EXPECT_FALSE(filt.update(42.50, LIFTER_TOP, true, 90.0F));  // < 50 ms settle_confirm_sec
  EXPECT_TRUE(filt.update(42.56, LIFTER_TOP, true, 90.0F));

  // After normal raw_xfm=1 resumes, sustained raw_xfm=0 (>= 0.30s) re-arms normally again.
  EXPECT_TRUE(filt.update(43.00, LIFTER_TOP, false, 90.0F));
  EXPECT_FALSE(filt.update(43.35, LIFTER_TOP, false, 90.0F));

  // Disabling debounce passes raw_xfm straight through untouched.
  LifterFilterConfig raw_cfg;
  raw_cfg.chatter_debounce_sec = 0.0;
  filt.setConfig(raw_cfg);
  EXPECT_FALSE(filt.update(43.40, LIFTER_BOTTOM, false, 7.40F));
  EXPECT_TRUE(filt.update(43.41, LIFTER_BOTTOM, true, 7.40F));
}

TEST(GimbalBridgeTest, EventTxScheduleImmediateCoalesceAndHeartbeat)
{
  // Event-driven mode: 100 Hz idle keepalive (10 ms), 2 ms minimum inter-TX gap (<= 500 Hz).
  EventTxConfig cfg;
  cfg.tx_period_us = 10000;
  cfg.tx_on_cmd_vel = true;
  cfg.min_tx_interval_us = 2000;

  EventTxState st;
  st.last_tx_us = -1;
  st.next_periodic_tx_us = 1010000;

  // First dirty command sends immediately with zero poll wait.
  EXPECT_TRUE(shouldSendTxNow(1000000, st, cfg, true));
  EXPECT_EQ(computeNextPollWaitUs(1000000, st, cfg, true), 0);
  markTxSent(1000000, st, cfg);
  EXPECT_EQ(st.last_tx_us, 1000000);
  EXPECT_EQ(st.next_periodic_tx_us, 1010000);

  // Second dirty command 200 us later is coalesced for the remaining 1800 us.
  EXPECT_FALSE(shouldSendTxNow(1000200, st, cfg, true));
  EXPECT_EQ(computeNextPollWaitUs(1000200, st, cfg, true), 1800);

  // At +2000 us it fires and pushes the idle keepalive deadline forward to now + 10000 us.
  EXPECT_TRUE(shouldSendTxNow(1002000, st, cfg, true));
  EXPECT_EQ(computeNextPollWaitUs(1002000, st, cfg, true), 0);
  markTxSent(1002000, st, cfg);
  EXPECT_EQ(st.last_tx_us, 1002000);
  EXPECT_EQ(st.next_periodic_tx_us, 1012000);

  // While idle (cmd_dirty=false), wait until keepalive deadline and fire at +10000 us.
  EXPECT_FALSE(shouldSendTxNow(1005000, st, cfg, false));
  EXPECT_EQ(computeNextPollWaitUs(1005000, st, cfg, false), 7000);
  EXPECT_TRUE(shouldSendTxNow(1012000, st, cfg, false));
  EXPECT_EQ(computeNextPollWaitUs(1012000, st, cfg, false), 0);

  // Legacy fixed-rate mode ignores dirty commands before next_periodic_tx_us and keeps exact 10 ms cadence.
  EventTxConfig legacy_cfg;
  legacy_cfg.tx_period_us = 10000;
  legacy_cfg.tx_on_cmd_vel = false;
  legacy_cfg.min_tx_interval_us = 2000;

  EventTxState legacy_st;
  legacy_st.last_tx_us = -1;
  legacy_st.next_periodic_tx_us = 2000000;

  EXPECT_FALSE(shouldSendTxNow(1995000, legacy_st, legacy_cfg, true));
  EXPECT_EQ(computeNextPollWaitUs(1995000, legacy_st, legacy_cfg, true), 5000);
  EXPECT_TRUE(shouldSendTxNow(2000200, legacy_st, legacy_cfg, true));
  markTxSent(2000200, legacy_st, legacy_cfg);
  EXPECT_EQ(legacy_st.next_periodic_tx_us, 2010000);
}

}  // namespace
