#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace ws {

constexpr size_t kMaxCommandBytes = 160;

struct DecodedCommand {
  enum Type { Ping, Status, Start, Stop, Settings, Invalid };

  Type type;
  uint16_t settings[5];
  const char* error;
};

namespace command_protocol_detail {

// The app emits fixed ASCII keys and command names. Read that wire grammar
// directly so duplicate keys and trailing bytes cannot disappear into a JSON
// object, and parsing a GATT write never allocates memory.
class FrameReader {
 public:
  FrameReader(const char* bytes, size_t length) : next_(bytes), end_(bytes + length) {}

  bool consume(char expected) {
    skipWhitespace();
    if (next_ == end_ || *next_ != expected) return false;
    ++next_;
    return true;
  }

  template <size_t N>
  bool consume(const char (&literal)[N]) {
    skipWhitespace();
    const size_t length = N - 1;
    if (static_cast<size_t>(end_ - next_) < length || memcmp(next_, literal, length) != 0) {
      return false;
    }
    next_ += length;
    return true;
  }

  bool atEnd() {
    skipWhitespace();
    return next_ == end_;
  }

  int readRegisterIndex() {
    if (!consume("\"DS") || end_ - next_ < 2 || next_[0] < '1' || next_[0] > '5' ||
        next_[1] != '"') {
      return -1;
    }
    const int index = *next_ - '1';
    next_ += 2;
    return index;
  }

  bool readSetting(uint16_t limit, uint16_t& setting) {
    uint32_t value=0;
    if(!readUnsigned(limit,value))return false;
    setting=static_cast<uint16_t>(value);return true;
  }

  bool readUnsigned(uint32_t limit, uint32_t& setting) {
    skipWhitespace();
    if (next_ == end_ || !isDigit(*next_)) return false;
    if (*next_ == '0') {
      setting = 0;
      ++next_;
      return true;  // The required delimiter rejects a second digit after zero.
    }

    uint64_t value = 0;
    while (next_ != end_ && isDigit(*next_)) {
      value = value * 10 + (*next_++ - '0');
      if (value > limit) return false;
    }
    setting = static_cast<uint32_t>(value);
    return true;
  }

 private:
  static bool isDigit(char byte) { return byte >= '0' && byte <= '9'; }

  void skipWhitespace() {
    while (next_ != end_ && (*next_ == ' ' || *next_ == '\t' || *next_ == '\r' || *next_ == '\n')) {
      ++next_;
    }
  }

  const char* next_;
  const char* end_;
};

inline DecodedCommand::Type readCommand(FrameReader& frame) {
  if (frame.consume("\"ping\"")) return DecodedCommand::Ping;
  if (frame.consume("\"status\"")) return DecodedCommand::Status;
  if (frame.consume("\"start\"")) return DecodedCommand::Start;
  if (frame.consume("\"stop\"")) return DecodedCommand::Stop;
  return DecodedCommand::Invalid;
}

inline bool readSettings(FrameReader& frame, uint16_t (&settings)[5]) {
  if (!frame.consume('{')) return false;

  unsigned seen = 0;
  for (int count = 0; count < 5; ++count) {
    if (count > 0 && !frame.consume(',')) return false;
    const int index = frame.readRegisterIndex();
    if (index < 0) return false;
    const unsigned bit = 1u << index;
    const uint16_t limit = index < 3 ? 100 : 5000;
    if ((seen & bit) || !frame.consume(':') || !frame.readSetting(limit, settings[index])) {
      return false;
    }
    seen |= bit;
  }
  return frame.consume('}');
}

}  // namespace command_protocol_detail

inline DecodedCommand decodeCommand(const char* bytes, size_t length) {
  using Command = DecodedCommand;
  if (!bytes || length == 0 || length > kMaxCommandBytes) {
    return {Command::Invalid, {}, "invalid_frame"};
  }

  command_protocol_detail::FrameReader frame(bytes, length);
  if (!frame.consume('{')) return {Command::Invalid, {}, "invalid_frame"};

  if (frame.consume("\"cmd\"")) {
    if (frame.consume(':')) {
      const auto type = command_protocol_detail::readCommand(frame);
      if (type != Command::Invalid && frame.consume('}') && frame.atEnd()) {
        return {type, {}, nullptr};
      }
    }
    return {Command::Invalid, {}, "invalid_command"};
  }

  if (frame.consume("\"set\"")) {
    Command command{Command::Settings, {}, nullptr};
    if (frame.consume(':') && command_protocol_detail::readSettings(frame, command.settings) &&
        frame.consume('}') && frame.atEnd()) {
      return command;
    }
    return {Command::Invalid, {}, "invalid_settings"};
  }

  return {Command::Invalid, {}, "invalid_frame"};
}

}  // namespace ws
