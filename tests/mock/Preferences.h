#pragma once
#include <cassert>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace mock {
inline std::map<std::string, std::vector<uint8_t>> nvs;
inline unsigned nvsWrites = 0;
inline bool nvsAllowed = true, failWrite = false;
}

class Preferences {
 public:
  bool begin(const char* name, bool readOnly = false) {
    assert(mock::nvsAllowed);
    space_ = std::string(name) + "/";
    readOnly_ = readOnly;
    return true;
  }
  size_t getBytesLength(const char* key) const {
    const auto i = mock::nvs.find(space_ + key);
    return i == mock::nvs.end() ? 0 : i->second.size();
  }
  size_t getBytes(const char* key, void* output, size_t size) const {
    if (!size || getBytesLength(key) != size) return 0;
    std::memcpy(output, mock::nvs.at(space_ + key).data(), size);
    return size;
  }
  bool isKey(const char* key) const { return mock::nvs.count(space_ + key) != 0; }
  bool remove(const char* key) {
    assert(mock::nvsAllowed);
    if (readOnly_ || mock::failWrite) return false;
    return mock::nvs.erase(space_ + key) != 0;
  }
  size_t putBytes(const char* key, const void* input, size_t size) {
    assert(mock::nvsAllowed);
    if (readOnly_ || mock::failWrite) return 0;
    const auto* bytes = static_cast<const uint8_t*>(input);
    mock::nvs[space_ + key] = {bytes, bytes + size};
    ++mock::nvsWrites;
    return size;
  }
 private:
  std::string space_;
  bool readOnly_ = false;
};
