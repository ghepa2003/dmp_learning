#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "haptic_dmp_learning/core/recording_launch_args.hpp"

using namespace haptic_dmp_learning::core::recording_launch;

namespace {

RecordingLaunchParams defaults() {
  RecordingLaunchParams p;
  p.run_id = "test_run";
  p.use_csv_playback = true;
  p.demo_csv_path = "";
  p.anchor_enabled = false;
  p.master_frame_offset_deg = 90.0;
  return p;
}

const std::vector<std::string> kLegacyDefaultArgs = {
    "ros2", "launch", "haptic_dmp_learning", "demo_replay_sync.launch.py",
    "run_id:=test_run",
    "use_csv_playback:=true"};

}  // namespace

TEST(RecordingLaunchArgs, Default90DegGivesLegacyVectorIdentical) {
  EXPECT_EQ(buildRecordingLaunchArgs(defaults()), kLegacyDefaultArgs);
}

TEST(RecordingLaunchArgs, ToleranceWithin1e9GivesLegacyVectorIdentical) {
  auto p = defaults();
  p.master_frame_offset_deg = 90.0 + 1e-10;
  EXPECT_EQ(buildRecordingLaunchArgs(p), kLegacyDefaultArgs);

  p.master_frame_offset_deg = 90.0 - 1e-10;
  EXPECT_EQ(buildRecordingLaunchArgs(p), kLegacyDefaultArgs);
}

TEST(RecordingLaunchArgs, Custom180DegAppendsArgumentWithDecimalDot) {
  auto p = defaults();
  p.master_frame_offset_deg = 180.0;
  const auto argv = buildRecordingLaunchArgs(p);
  std::vector<std::string> expected = kLegacyDefaultArgs;
  expected.push_back("master_frame_offset_deg:=180.0");
  EXPECT_EQ(argv, expected);
}

TEST(RecordingLaunchArgs, CustomArbitraryDegWithAnchorAndCsv) {
  auto p = defaults();
  p.use_csv_playback = false;
  p.demo_csv_path = "/path/to/demo.csv";
  p.anchor_enabled = true;
  p.anchor_position_m = {0.4, 0.0, 0.5};
  p.anchor_orientation_xyzw = {1.0, 0.0, 0.0, 0.0};
  p.master_frame_offset_deg = 180.0;

  const auto argv = buildRecordingLaunchArgs(p);
  const std::vector<std::string> expected = {
      "ros2", "launch", "haptic_dmp_learning", "demo_replay_sync.launch.py",
      "run_id:=test_run",
      "use_csv_playback:=false",
      "demo_csv_path:=/path/to/demo.csv",
      "anchor_enabled:=true",
      "anchor_position_m:=0.40000000000000002,0,0.5",
      "anchor_orientation_xyzw:=1,0,0,0",
      "master_frame_offset_deg:=180.0"};
  EXPECT_EQ(argv, expected);
}
