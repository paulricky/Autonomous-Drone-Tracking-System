#include <gtest/gtest.h>

#include <fstream>
#include <set>

#include "robotics_core/cleanflight_control.hpp"
#include "robotics_core/msp.hpp"

using namespace robotics::flight;
// Deterministic fictitious plant parameters. These are never commissioning data.
static CleanflightConfig laboratory_config() {
  CleanflightConfig c;
  c.max_tilt = .4;
  c.max_yaw_rate = .6;
  c.yaw_gain = 1;
  c.yaw_damping = .2;
  c.roll_us_per_rad = c.pitch_us_per_rad = c.yaw_us_per_rad_s = 400;
  c.roll_sign = c.pitch_sign = c.yaw_sign = 1;
  c.state_max_age = c.feedback_max_age = c.command_max_age = .15;
  c.max_position_variance = .1;
  c.takeoff_height = .4;
  c.vertical_speed = .2;
  c.landing_speed = .1;
  c.ground_height = .15;
  c.ground_tolerance = .025;
  c.ground_speed = .08;
  c.ground_dwell = .5;
  c.operation_timeout = 20;
  c.max_acceleration = 2;
  c.max_jerk = 10;
  c.battery_min = 10;
  c.battery_max = 13;
  c.max_attitude_variance = .1;
  c.ground_angular_speed = .08;
  c.channel_map = {0, 1, 2, 3, 4, 5, 6, 7};
  c.neutral = {1500, 1500, 1500, 1000, 1000, 2000, 1000, 1000};
  c.arm_aux = 4;
  c.angle_aux = 5;
  c.arm_on = 2000;
  c.arm_off = 1000;
  c.angle_on = 2000;
  c.idle_throttle = 1000;
  c.throttle_us = {1000, 1400, 1800};
  c.specific_thrust = {0, 9.80665, 19.6133};
  c.hold_gains = {2, 2, 2, 1, .15};
  return c;
}
struct CleanflightTest : testing::Test {
  CleanflightConfig config = laboratory_config();
  CleanflightControl controller{config};
  FlightObservation state;
  CleanflightFeedback feedback;
  double t = 1;
  void SetUp() override {
    state.localized = state.attitude_valid = state.range_valid = true;
    state.position_variance = state.attitude_variance = .01;
    state.range = .15;
    state.battery_voltage = 11.5;
    feedback.connected = feedback.identity_verified = feedback.settings_verified = true;
    feedback.pilot_enabled = feedback.independent_recovery_verified = true;
  }
  FlightControlOutput tick() {
    t += .01;
    state.stamp = state.range_stamp = feedback.stamp = t;
    controller.clearance(true, true, true, t);
    return controller.update(t, state, feedback);
  }
  void ground() {
    for (int i = 0; i < 60; ++i)
      tick();
  }
  void arm() {
    ground();
    controller.authorize(true, t);
    ASSERT_TRUE(controller.request("ARM", t, state, feedback));
    ASSERT_EQ(tick().phase, FlightPhase::Arming);
    feedback.armed = feedback.angle_mode = true;
    ASSERT_EQ(tick().phase, FlightPhase::Armed);
  }
};
TEST(CleanflightConfig, MissingOrInventedResponseCannotPass) {
  EXPECT_FALSE(CleanflightConfig{}.validate());
  auto c = laboratory_config();
  ASSERT_TRUE(c.validate());
  c.channel_map[1] = 0;
  EXPECT_FALSE(c.validate());
  c = laboratory_config();
  c.specific_thrust = {0, 1, 2};
  EXPECT_FALSE(c.validate());
  c = laboratory_config();
  c.roll_sign = 0;
  EXPECT_FALSE(c.validate());
  c = laboratory_config();
  c.ground_height = .01;
  EXPECT_FALSE(c.validate());
  c = laboratory_config();
  c.ground_height = .05;  // Stereo body-origin clearance is not the Sharp 10 cm minimum.
  EXPECT_TRUE(c.validate());
}
TEST_F(CleanflightTest, StartupEnableAndTransmittedArmingRemainDistinct) {
  ground();
  EXPECT_FALSE(tick().channels);
  EXPECT_FALSE(controller.request("ARM", t, state, feedback));
  controller.authorize(true, t);
  ASSERT_TRUE(controller.request("ARM", t, state, feedback));
  auto result = tick();
  ASSERT_TRUE(result.channels);
  EXPECT_EQ(result.phase, FlightPhase::Arming);
  EXPECT_EQ((*result.channels)[4], 2000);
  for (int i = 0; i < 10; ++i)
    EXPECT_EQ(tick().phase, FlightPhase::Arming);
  // Receiving an MSP write ACK is deliberately not an input to this transition.
  EXPECT_FALSE(controller.request("TAKEOFF", t, state, feedback));
  feedback.armed = feedback.angle_mode = true;
  EXPECT_EQ(tick().phase, FlightPhase::Armed);
}
TEST_F(CleanflightTest, TakeoffRequiresClearanceAndCannotRepeatOrDisarmAirborne) {
  arm();
  controller.clearance(false, true, true, t + .001);
  EXPECT_FALSE(controller.request("TAKEOFF", t + .001, state, feedback));
  tick();
  ASSERT_TRUE(controller.request("TAKEOFF", t, state, feedback));
  EXPECT_FALSE(controller.request("TAKEOFF", t, state, feedback));
  state.position[2] = .2;
  state.range = .35;
  EXPECT_FALSE(controller.request("DISARM", t, state, feedback));
  EXPECT_TRUE(tick().channels);
  state.position[2] = .4;
  state.range = .55;
  EXPECT_EQ(tick().phase, FlightPhase::Hold);
  ASSERT_TRUE(controller.motion({.2, 0, 0}, 0, t + .001, false));
  EXPECT_EQ(tick().phase, FlightPhase::Navigating);
}
TEST_F(CleanflightTest, DisconnectStaleDataAndReconnectionNeverResumeArmedOutput) {
  arm();
  ASSERT_TRUE(controller.request("TAKEOFF", t, state, feedback));
  state.position[2] = .3;
  state.range = .45;
  tick();
  feedback.connected = false;
  auto result = tick();
  EXPECT_EQ(result.phase, FlightPhase::Fault);
  EXPECT_FALSE(result.channels);
  feedback.connected = true;
  controller.authorize(true, t);
  EXPECT_FALSE(tick().channels);
  EXPECT_TRUE(controller.latched());
  EXPECT_FALSE(controller.request("ARM", t, state, feedback));
  EXPECT_FALSE(controller.request("HOLD", t, state, feedback));
}
TEST_F(CleanflightTest, LandingNeedsGroundDwellAndDisarmingNeedsControllerFeedback) {
  arm();
  ASSERT_TRUE(controller.request("TAKEOFF", t, state, feedback));
  state.position[2] = .3;
  state.range = .45;
  tick();
  ASSERT_TRUE(controller.request("LAND", t, state, feedback));
  EXPECT_TRUE(controller.latched());
  EXPECT_FALSE(controller.request("DISARM", t, state, feedback));
  state.position[2] = 0;
  state.range = .15;
  ground();
  EXPECT_EQ(tick().phase, FlightPhase::Landed);
  ASSERT_TRUE(controller.request("DISARM", t, state, feedback));
  EXPECT_EQ(tick().phase, FlightPhase::Disarming);
  feedback.armed = false;
  EXPECT_EQ(tick().phase, FlightPhase::Disarmed);
  EXPECT_TRUE(tick().safe_to_shutdown);
}
TEST_F(CleanflightTest, NonfiniteUncertainStateAndMissedDeadlinesInhibit) {
  arm();
  ASSERT_TRUE(controller.request("TAKEOFF", t, state, feedback));
  state.position_variance = 1;
  EXPECT_FALSE(tick().channels);
  EXPECT_EQ(controller.phase(), FlightPhase::Fault);
}
TEST(MspFlightPackets, AttitudeSignedUnitsImuAndEightChannelsAreValidated) {
  auto a = robotics::msp::decode_attitude({108, {0x9c, 0xff, 0xc8, 0, 0x5a, 0}, false});
  ASSERT_TRUE(a);
  EXPECT_NEAR(a->radians[0], -10 * 3.141592653589793 / 180, 1e-12);
  EXPECT_NEAR(a->radians[2], 3.141592653589793 / 2, 1e-12);
  EXPECT_FALSE(robotics::msp::decode_attitude({108, {0}, false}));
  EXPECT_FALSE(robotics::msp::decode_raw_imu({102, std::vector<std::uint8_t>(17), false}));
  auto wire = robotics::msp::encode_rc_channels({1500, 1500, 1500, 1000, 1000, 2000, 1000, 1000});
  EXPECT_EQ(wire.size(), 22u);
  EXPECT_EQ(wire[3], 16);
  EXPECT_EQ(wire[4], 200);
}
TEST_F(CleanflightTest, SpaceRetainsControlledHoldAndDoesNotBecomeLanding) {
  arm();
  ASSERT_TRUE(controller.request("TAKEOFF", t, state, feedback));
  state.position[2] = .4;
  state.range = .55;
  tick();
  ASSERT_TRUE(controller.request("HOLD", t, state, feedback));
  controller.authorize(false, t);
  auto held = tick();
  EXPECT_EQ(held.phase, FlightPhase::Hold);
  EXPECT_TRUE(held.channels);
  EXPECT_FALSE(held.emergency);
  EXPECT_FALSE(controller.motion({.1, 0, 0}, 0, t + .001, false));
  controller.authorize(true, t);
  EXPECT_TRUE(controller.motion({.1, 0, 0}, 0, t + .002, false));
}
TEST_F(CleanflightTest, RepeatedRecoveryCannotClearCriticalFault) {
  arm();
  ASSERT_TRUE(controller.request("TAKEOFF", t, state, feedback));
  state.position[2] = .3;
  state.range = .45;
  tick();
  feedback.connected = false;
  tick();
  feedback.connected = true;
  controller.request("EMERGENCY", t, state, feedback);
  auto result = tick();
  EXPECT_EQ(result.phase, FlightPhase::Fault);
  EXPECT_FALSE(result.channels);
}
TEST(CleanflightProfile, RejectsUnverifiedLayoutsOverflowAndUnsafeReceiverModes) {
  std::ifstream file(CLEANFLIGHT_FIXTURE);
  nlohmann::json record;
  file >> record;
  EXPECT_NO_THROW(CleanflightProfile::load(record));
  for (auto invalid : {70000, -1}) {
    auto broken = record;
    broken["control"]["arm_on"] = invalid;
    EXPECT_THROW(CleanflightProfile::load(broken), std::invalid_argument);
  }
  for (const auto* command : {"1", "75", "114", "160"}) {
    auto broken = record;
    broken["expected_packets"][command] = "00";
    EXPECT_THROW(CleanflightProfile::load(broken), std::invalid_argument);
  }
  auto broken = record;
  broken["expected_packets"]["36"] = "03410000";
  EXPECT_THROW(CleanflightProfile::load(broken), std::invalid_argument);
  broken = record;
  broken["evidence"]["independent_recovery_test"] = "";
  EXPECT_THROW(CleanflightProfile::load(broken), std::invalid_argument);
}
TEST(CleanflightProfile, InstalledCleanflight241UsesVersionedSnapshotsAndRetainsFailsafeGates) {
  std::ifstream file(CLEANFLIGHT_FIXTURE);
  nlohmann::json record;
  file >> record;
  auto& packets = record["expected_packets"];
  packets["1"] = "000127";
  packets["3"] = "020401";
  packets["4"] = "53524633000000020a5350524143494e4746330a5350524143494e47463300";
  packets["44"] = "006c07dc051a0400750343080213280500000000000000";
  packets["77"] = record["expected_packets"]["77"].get<std::string>() + std::string(60, '0');
  packets["111"] = record["expected_packets"]["111"].get<std::string>() + "646400";
  packets["32"] = "212a2300000100";  // simulated ADC battery settings, not aircraft evidence
  packets["131"] = "2e04d007e803";
  packets.erase("114");
  ASSERT_NO_THROW(CleanflightProfile::load(record));
  auto broken = record;
  broken["expected_packets"]["75"] =
      "040ae80300640001";  // observed DROP setting must remain rejected
  EXPECT_THROW(CleanflightProfile::load(broken), std::invalid_argument);
  for (const auto* command : {"32", "131", "44", "4"}) {
    broken = record;
    broken["expected_packets"][command] = "00";
    EXPECT_THROW(CleanflightProfile::load(broken), std::invalid_argument);
  }
}

TEST(ManualReceiver, MinimalProfileNeedsNoAutonomousMeasurements) {
  std::ifstream file(CLEANFLIGHT_FIXTURE);
  nlohmann::json j;
  file >> j;
  j.erase("imu");
  j.erase("navigation");
  const std::set<std::string> receiver_keys{
      "channel_map", "neutral",  "arm_aux",       "angle_aux",        "arm_on",
      "arm_off",     "angle_on", "idle_throttle", "feedback_max_age", "command_max_age"};
  auto original = j["control"];
  j["control"] = nlohmann::json::object();
  for (const auto& key : receiver_keys)
    j["control"][key] = original.at(key);
  for (const auto* key :
       {"ground_detector_test", "thrust_and_voltage_test", "imu_axis_scale_bias_test",
        "timing_test", "takeoff_landing_clearance_test"})
    j["evidence"].erase(key);
  EXPECT_NO_THROW(CleanflightProfile::load(j, true));
  EXPECT_THROW(CleanflightProfile::load(j), std::exception);
  j["expected_packets"]["64"] = "0100020304050607";
  EXPECT_THROW(CleanflightProfile::load(j, true), std::exception);
}

TEST(ManualReceiver, AuthorityBoundsAngleAndConfirmedDisarm) {
  auto config = laboratory_config();
  config.channel_map = {1, 0, 3, 2, 4, 5, 7, 6};
  ManualReceiverControl manual(config);
  CleanflightFeedback f;
  f.connected = f.identity_verified = f.settings_verified = f.angle_mode = true;
  f.stamp = 1;
  ASSERT_TRUE(manual.pilot({0, 0, 0, 0}, 1));
  EXPECT_FALSE(manual.request("ARM", 1, f));
  EXPECT_FALSE(manual.update(1, f).channels);
  f.pilot_enabled = true;
  ASSERT_TRUE(manual.update(1, f).channels);
  EXPECT_FALSE(manual.request("TAKEOFF", 1, f));
  EXPECT_TRUE(manual.request("ARM", 1, f));
  auto channels = *manual.update(1, f).channels;
  EXPECT_EQ(channels[4], config.arm_on);
  EXPECT_EQ(channels[5], config.angle_on);
  EXPECT_EQ(channels[2], config.idle_throttle);
  f.armed = true;
  f.stamp = 1.01;
  ASSERT_TRUE(manual.pilot({1, -1, .5, .6}, 1.01));
  channels = *manual.update(1.01, f).channels;
  EXPECT_EQ(channels[1], 2000);
  EXPECT_EQ(channels[0], 1000);
  EXPECT_EQ(channels[3], 1750);
  EXPECT_EQ(channels[2], 1600);
  EXPECT_FALSE(manual.pilot({0, 0, 0, 1.1}, 1.02));
  EXPECT_FALSE(manual.pilot({0, 0, NAN, 0}, 1.02));
  EXPECT_FALSE(manual.request("DISARM_GROUNDED", 1.01, f));
  EXPECT_FALSE(manual.request("DISARM", 1.01, f));
  ASSERT_TRUE(manual.pilot({0, 0, 0, 0}, 1.03));
  f.stamp = 1.03;
  EXPECT_TRUE(manual.request("DISARM_GROUNDED", 1.03, f));
  EXPECT_EQ((*manual.update(1.03, f).channels)[4], config.arm_off);
  f.armed = false;
  EXPECT_TRUE(manual.update(1.03, f).safe_to_shutdown);
}

TEST(ManualReceiver, LossEmergencyAndReconnectNeverReplayThrottleOrArm) {
  for (int fault = 0; fault < 6; ++fault) {
    ManualReceiverControl manual(laboratory_config());
    CleanflightFeedback f;
    f.connected = f.identity_verified = f.settings_verified = f.angle_mode = f.pilot_enabled = true;
    f.stamp = 1;
    ASSERT_TRUE(manual.pilot({0, 0, 0, 0}, 1));
    ASSERT_TRUE(manual.request("ARM", 1, f));
    f.armed = true;
    ASSERT_TRUE(manual.pilot({.2, .1, .1, .4}, 1.01));
    f.stamp = 1.01;
    ASSERT_TRUE(manual.update(1.01, f).channels);
    double now = 1.02;
    if (fault == 0)
      now = 1.3;
    if (fault == 1)
      f.connected = false;
    if (fault == 2)
      f.pilot_enabled = false;
    if (fault == 3)
      f.angle_mode = false;
    if (fault == 4)
      f.settings_verified = false;
    if (fault == 5)
      manual.request("EMERGENCY", now, f);
    EXPECT_FALSE(manual.update(now, f).channels);
    f.connected = f.pilot_enabled = f.angle_mode = f.settings_verified = true;
    f.armed = false;
    f.stamp = 2;
    manual.pilot({0, 0, 0, 0}, 2);
    EXPECT_FALSE(manual.request("ARM", 2, f));
    EXPECT_FALSE(manual.update(2, f).channels);
  }
}

TEST(ManualReceiver, RearmAfterConfirmedRequestedDisarmBeforeNextControlTick) {
  ManualReceiverControl manual(laboratory_config());
  CleanflightFeedback f;
  f.connected = f.identity_verified = f.settings_verified = f.angle_mode = f.pilot_enabled = true;
  f.stamp = 1;
  manual.pilot({0, 0, 0, 0}, 1);
  ASSERT_TRUE(manual.request("ARM", 1, f));
  f.armed = true;
  ASSERT_TRUE(manual.update(1, f).channels);
  ASSERT_TRUE(manual.request("DISARM_GROUNDED", 1, f));
  f.armed = false;
  // STATUS and operator callbacks can run before the next 200 Hz policy update.
  ASSERT_TRUE(manual.request("ARM", 1, f));
  const auto output = manual.update(1, f);
  EXPECT_FALSE(output.emergency);
  ASSERT_TRUE(output.channels);
  EXPECT_EQ((*output.channels)[4], 2000);
}

TEST(ManualReceiver, InitialAuthorizedStreamIsNeutralEvenWithNonzeroPilotInput) {
  const auto config = laboratory_config();
  ManualReceiverControl manual(config);
  CleanflightFeedback f;
  f.connected = f.identity_verified = f.settings_verified = f.pilot_enabled = true;
  f.stamp = 1;
  ASSERT_TRUE(manual.pilot({.8, -.5, .3, .7}, 1));
  const auto result = manual.update(1, f);
  ASSERT_TRUE(result.channels);
  for (int i = 0; i < 3; ++i)
    EXPECT_EQ((*result.channels)[i], config.neutral[i]);
  EXPECT_EQ((*result.channels)[3], config.idle_throttle);
  EXPECT_EQ((*result.channels)[4], config.arm_off);
  EXPECT_EQ((*result.channels)[5], config.angle_on);
  EXPECT_FALSE(manual.request("ARM", 1, f));
}

TEST(ManualProfile, DropIsManualOnlyAndUnsupportedRecoveryRemainsReadOnly) {
  std::ifstream file(CLEANFLIGHT_FIXTURE);
  nlohmann::json record;
  file >> record;
  record["expected_packets"]["75"] = "040ae80300640001";
  EXPECT_THROW(CleanflightProfile::load(record), std::invalid_argument);
  const auto manual = CleanflightProfile::load(record, true);
  EXPECT_EQ(manual.recovery_policy, "native_drop");
  EXPECT_TRUE(manual.recovery_blocker.empty());
  record["evidence"].erase("independent_recovery_test");
  EXPECT_THROW(CleanflightProfile::load(record, true), std::invalid_argument);
  EXPECT_EQ(CleanflightProfile::load(record, true, true).missing_evidence,
            (std::vector<std::string>{"independent_recovery_test"}));
  for (const auto* unsupported : {"000ae80300640001", "040ae80301640001", "040ae80300640002"}) {
    record["expected_packets"]["75"] = unsupported;
    const auto diagnostic = CleanflightProfile::load(record, true, true);
    EXPECT_EQ(diagnostic.recovery_policy, "unsupported");
    EXPECT_FALSE(diagnostic.recovery_blocker.empty());
    EXPECT_THROW(CleanflightProfile::load(record, true), std::invalid_argument);
  }
}

TEST(ManualReceiver, ExpiredPilotRejectsArmEvenWithCurrentControllerStatus) {
  ManualReceiverControl manual(laboratory_config());
  CleanflightFeedback f;
  f.connected = f.identity_verified = f.settings_verified = f.angle_mode = f.pilot_enabled = true;
  manual.pilot({0, 0, 0, 0}, 1);
  f.stamp = 1.2;
  std::string reason;
  EXPECT_FALSE(manual.request("ARM", 1.2, f, &reason));
  EXPECT_NE(reason.find("pilot input expired"), std::string::npos);
  EXPECT_FALSE(manual.update(1.2, f).channels);
  ASSERT_TRUE(manual.pilot({0, 0, 0, 0}, 1.2));
  EXPECT_TRUE(manual.request("ARM", 1.2, f, &reason));
  ASSERT_TRUE(manual.update(1.2, f).channels);
  EXPECT_EQ((*manual.update(1.2, f).channels)[4], 2000);
}

TEST(ManualProfile, IncompleteEvidenceIsInspectibleButNeverPassesStrictFlightValidation) {
  std::ifstream file(CLEANFLIGHT_FIXTURE);
  nlohmann::json record;
  file >> record;
  record["evidence"] = nlohmann::json::object();
  EXPECT_THROW(CleanflightProfile::load(record), std::invalid_argument);
  EXPECT_THROW(CleanflightProfile::load(record, false, true), std::invalid_argument);
  EXPECT_THROW(CleanflightProfile::load(record, true), std::invalid_argument);
  const auto profile = CleanflightProfile::load(record, true, true);
  EXPECT_EQ(profile.missing_evidence.size(), 8U);
  EXPECT_EQ(profile.missing_evidence.front(), "technician");
  auto broken = record;
  broken["expected_packets"]["64"] = "0100020304050607";
  EXPECT_THROW(CleanflightProfile::load(broken, true, true), std::invalid_argument);
  broken = record;
  broken["control"]["idle_throttle"] = 1800;
  EXPECT_THROW(CleanflightProfile::load(broken, true, true), std::invalid_argument);

  // Existing Cleanflight 2.4.1/API 1.39 inventory layout, including AETR and no MSP_MISC.
  auto& packets = record["expected_packets"];
  packets["1"] = "000127";
  packets["3"] = "020401";
  packets["4"] = "53524633000000020a5350524143494e4746330a5350524143494e47463300";
  packets["44"] = "006c07dc051a0400750343080213280500000000000000";
  packets["77"] = packets["77"].get<std::string>() + std::string(60, '0');
  packets["111"] = packets["111"].get<std::string>() + "646400";
  packets["32"] = "212a2300000100";
  packets["131"] = "2e04d007e803";
  packets["64"] = "0001030204050607";
  packets["34"] = "0000203001012030";
  packets.erase("114");
  record["control"]["channel_map"] = {0, 1, 3, 2, 4, 5, 6, 7};
  const auto modern = CleanflightProfile::load(record, true, true);
  EXPECT_EQ(modern.control.channel_map[3], 2);
  EXPECT_EQ(modern.verification_throttle_limit, 1070);
  EXPECT_EQ(modern.missing_evidence.size(), 8U);
}
