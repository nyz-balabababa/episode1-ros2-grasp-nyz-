#pragma once
#include <algorithm>
#include <cctype>
#include <regex>
#include <stdexcept>
#include <string>
namespace episode_vla {
// Simulation scoring only; language is forwarded unchanged to the VLA policy.
inline std::string task_target_color(const std::string & instruction, const std::string & configured) {
  if (configured == "red" || configured == "blue") return configured;
  if (configured != "auto") throw std::invalid_argument("target_color must be auto, red or blue");
  static const std::regex pattern(
    "(pick[[:space:]]+up|grasp)[[:space:]]+(the[[:space:]]+)?(red|blue)[[:space:]]+(cube|block)",
    std::regex::icase);
  std::smatch match;
  if (!std::regex_search(instruction, match, pattern)) return "red"; // Legacy single-red task.
  auto color = match[3].str();
  std::transform(color.begin(), color.end(), color.begin(),
    [](unsigned char c) {return std::tolower(c);});
  return color;
}
}
