// Where the nodes log: $HOPCOPTER_DATA_DIR, else ~/hopcopter-bmp/data. Every node's data_dir
// parameter defaults to a folder under it, so the same checkout logs correctly on any machine.
#pragma once

#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <string>

namespace hopcopter_perception
{
// Local time as YYYY-mm-dd_HH-MM-SS, for log file names.
inline std::string wall_stamp()
{
  const auto t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  std::ostringstream s;
  s << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");
  return s.str();
}

inline std::string data_root()
{
  const char * dir = std::getenv("HOPCOPTER_DATA_DIR");
  if (dir && *dir) {
    return dir;
  }
  const char * home = std::getenv("HOME");
  return std::string(home ? home : ".") + "/hopcopter-bmp/data";
}
}  // namespace hopcopter_perception
