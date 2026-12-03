#pragma once

#include <algorithm>
#include <string>

namespace px4_slam_ego_bridge
{

inline std::string normalize_ns(std::string ns)
{
  ns.erase(std::remove_if(ns.begin(), ns.end(), [](char c){return c == ' ';}), ns.end());
  while (!ns.empty() && ns.front() == '/') ns.erase(ns.begin());
  while (!ns.empty() && ns.back() == '/') ns.pop_back();
  return ns;
}

inline std::string with_ns(const std::string & ns, const std::string & topic)
{
  const auto clean = normalize_ns(ns);
  return clean.empty() ? topic : "/" + clean + topic;
}

template<typename MsgT>
inline std::string versioned_topic(const std::string & ns, const std::string & base)
{
  std::string out = with_ns(ns, base);
  if (MsgT::MESSAGE_VERSION != 0) {
    out += "_v" + std::to_string(MsgT::MESSAGE_VERSION);
  }
  return out;
}

inline std::string unversioned_topic(const std::string & ns, const std::string & base)
{
  return with_ns(ns, base);
}

}  // namespace px4_slam_ego_bridge
