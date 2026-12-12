// Where the nodes log: $HOPCOPTER_DATA_DIR, else ~/hopcopter-bmp/data. Every node's data_dir
// parameter defaults to a folder under it, so the same checkout logs correctly on any machine.
#pragma once

#include <cstdlib>
#include <string>

namespace hopcopter_perception
{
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
