#pragma once

#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

namespace haptic_dmp_learning {
namespace core {
namespace recording_launch {

struct RecordingLaunchParams {
  std::string run_id;
  bool use_csv_playback = true;
  std::string demo_csv_path;
  bool anchor_enabled = false;
  std::vector<double> anchor_position_m;
  std::vector<double> anchor_orientation_xyzw;
  double master_frame_offset_deg = 90.0;
};

inline std::string formatOffsetDeg(double deg) {
  std::ostringstream oss;
  oss.imbue(std::locale::classic());
  oss << deg;
  std::string s = oss.str();
  if (s.find('.') == std::string::npos && s.find('e') == std::string::npos && s.find('E') == std::string::npos) {
    s += ".0";
  }
  return s;
}

inline std::string listArg(const std::string& key, const std::vector<double>& v) {
  std::string out = key + ":=";
  for (std::size_t i = 0; i < v.size(); ++i) {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%.17g", v[i]);
    out += (i ? "," : "");
    out += buf;
  }
  return out;
}

/**
 * @brief Argument vector of `ros2 launch haptic_dmp_learning demo_replay_sync.launch.py ...`.
 *
 * If master_frame_offset_deg == 90.0 (tolerance 1e-9), the returned vector is IDENTICAL
 * to the legacy vector. If different, "master_frame_offset_deg:=<valore>" is appended.
 */
inline std::vector<std::string> buildRecordingLaunchArgs(const RecordingLaunchParams& p) {
  std::vector<std::string> argv = {
      "ros2", "launch", "haptic_dmp_learning", "demo_replay_sync.launch.py",
      "run_id:=" + p.run_id,
      std::string("use_csv_playback:=") + (p.use_csv_playback ? "true" : "false")};
  if (!p.demo_csv_path.empty()) {
    argv.push_back("demo_csv_path:=" + p.demo_csv_path);
  }
  if (p.anchor_enabled) {
    argv.push_back("anchor_enabled:=true");
    argv.push_back(listArg("anchor_position_m", p.anchor_position_m));
    argv.push_back(listArg("anchor_orientation_xyzw", p.anchor_orientation_xyzw));
  }
  constexpr double kDefaultOffsetDeg = 90.0;
  constexpr double kOffsetTol = 1e-9;
  if (std::abs(p.master_frame_offset_deg - kDefaultOffsetDeg) > kOffsetTol) {
    argv.push_back("master_frame_offset_deg:=" + formatOffsetDeg(p.master_frame_offset_deg));
  }
  return argv;
}

}  // namespace recording_launch
}  // namespace core
}  // namespace haptic_dmp_learning
