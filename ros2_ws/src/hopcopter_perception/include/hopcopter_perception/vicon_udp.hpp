// Vicon Tracker's UDP object stream, as the reference hardware code read it
// (rislab-hopcopter, hardware-local-planning: RisLib/UdpReceiver.py, DataProcessorViCON;
// port 51001). Each packet:
//   uint32 FrameNumber, uint8 ItemsInBlock, then per item
//   uint8 ItemID, uint16 ItemDataSize, then ItemDataSize bytes:
//     char[24] ItemName (zero-padded), double TransX, TransY, TransZ [mm],
//     double RotX, RotY, RotZ [rad]
// all little-endian. The rotation is R = Rx(RotX) Ry(RotY) Rz(RotZ), the reference's conversion,
// which it flew with. An object Tracker has lost comes as all zeros.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace hopcopter_perception
{

struct ViconObject
{
  uint32_t frame = 0;
  uint8_t id = 0;
  std::string name;
  Eigen::Vector3d p = Eigen::Vector3d::Zero();            // [m]
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  // world <- object
  bool tracked = false;                                   // not all zeros
};

// The rotation of Vicon's Euler angles, as the reference converted them.
inline Eigen::Quaterniond vicon_rotation(double rx, double ry, double rz)
{
  return Eigen::Quaterniond(
    Eigen::AngleAxisd(rx, Eigen::Vector3d::UnitX()) *
    Eigen::AngleAxisd(ry, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(rz, Eigen::Vector3d::UnitZ()));
}

// Every object in a packet; empty if the packet is malformed.
inline std::vector<ViconObject> parse_vicon(const uint8_t * data, size_t n)
{
  std::vector<ViconObject> out;
  if (n < 5) {
    return out;
  }
  uint32_t frame;
  std::memcpy(&frame, data, 4);
  const int items = data[4];
  size_t off = 5;
  for (int k = 0; k < items; ++k) {
    if (off + 3 > n) {
      return {};
    }
    ViconObject o;
    o.frame = frame;
    o.id = data[off];
    uint16_t size;
    std::memcpy(&size, data + off + 1, 2);
    const size_t body = off + 3;
    if (size < 24 + 48 || body + size > n) {
      return {};
    }
    const char * name = reinterpret_cast<const char *>(data + body);
    o.name.assign(name, strnlen(name, 24));
    double v[6];
    std::memcpy(v, data + body + 24, sizeof(v));
    o.p = Eigen::Vector3d(v[0], v[1], v[2]) * 1e-3;
    o.q = vicon_rotation(v[3], v[4], v[5]);
    o.tracked = false;
    for (double x : v) {
      o.tracked = o.tracked || x != 0.0;
    }
    out.push_back(o);
    off = body + size;
  }
  return out;
}

// The object named `name`, or (name empty) the one with ItemID `id`.
inline std::optional<ViconObject> find_vicon(
  const std::vector<ViconObject> & objects, const std::string & name, int id)
{
  for (const auto & o : objects) {
    if (name.empty() ? o.id == id : o.name == name) {
      return o;
    }
  }
  return std::nullopt;
}

// A packet with these objects (for tests): name, ItemID, position [m], Euler angles [rad].
struct ViconTestObject
{
  std::string name;
  uint8_t id;
  Eigen::Vector3d p;
  Eigen::Vector3d rot;
};
inline std::vector<uint8_t> encode_vicon(uint32_t frame, const std::vector<ViconTestObject> & objs)
{
  std::vector<uint8_t> b(5);
  std::memcpy(b.data(), &frame, 4);
  b[4] = static_cast<uint8_t>(objs.size());
  for (const auto & o : objs) {
    const uint16_t size = 72;
    const size_t off = b.size();
    b.resize(off + 3 + size, 0);
    b[off] = o.id;
    std::memcpy(b.data() + off + 1, &size, 2);
    std::memcpy(b.data() + off + 3, o.name.data(), std::min<size_t>(o.name.size(), 24));
    const double v[6] = {o.p.x() * 1e3, o.p.y() * 1e3, o.p.z() * 1e3, o.rot.x(), o.rot.y(), o.rot.z()};
    std::memcpy(b.data() + off + 3 + 24, v, sizeof(v));
  }
  return b;
}

}  // namespace hopcopter_perception
