#pragma once
#include <cstdio>
#include <string>

// printf into a std::string, for the fragments a log line is assembled from.
// Longer than the buffer is cut, not an error.
template <typename... Args>
std::string strFormat(const char * fmt, Args... args)
{
  char buf[512];
  std::snprintf(buf, sizeof(buf), fmt, args...);
  return buf;
}
