#include <cpp_hydrolab_mission/libhelpers.h>

#include <algorithm>
#include <cctype>

std::string libhelpers::to_lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return s;
}

std::string libhelpers::strip(const std::string &s) {
  auto is_space = [](unsigned char c) { return std::isspace(c) != 0; };

  size_t start = 0;
  while (start < s.size() && is_space(s[start])) {
    ++start;
  }

  size_t end = s.size();
  while (end > start && is_space(s[end - 1])) {
    --end;
  }

  return s.substr(start, end - start);
}
