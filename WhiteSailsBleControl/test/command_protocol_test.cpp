#include "command_protocol.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace {

int checks = 0;

void check(bool condition, const char* name) {
  ++checks;
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", name);
    std::exit(EXIT_FAILURE);
  }
}

void expectInvalid(const char* name, const char* bytes, size_t length) {
  const auto command = ws::decodeCommand(bytes, length);
  check(command.type == ws::DecodedCommand::Invalid && command.error != nullptr, name);
}

void decodesAppCommands() {
  using Command = ws::DecodedCommand;
  const struct {
    const char* frame;
    Command::Type type;
  } cases[] = {
      {"{\"cmd\":\"ping\"}", Command::Ping},
      {"{\"cmd\":\"status\"}\n", Command::Status},
      {"{\"cmd\":\"start\"}\n", Command::Start},
      {" \t\r\n{ \"cmd\" : \"stop\" }\r\n", Command::Stop},
  };
  for (const auto& example : cases) {
    const auto command = ws::decodeCommand(example.frame, std::strlen(example.frame));
    check(command.type == example.type && command.error == nullptr, example.frame);
  }
}

void decodesSettingsByRegisterNumber() {
  constexpr char frame[] =
      "{\"set\":{ \"DS5\": 5000, \"DS3\": 9, \"DS2\": 100, \"DS4\": 4999, \"DS1\": 0 }}\n";
  const auto command = ws::decodeCommand(frame, sizeof(frame) - 1);
  check(command.type == ws::DecodedCommand::Settings && command.error == nullptr,
        "accept settings within the pressure and timer boundaries");
  const uint16_t expected[] = {0, 100, 9, 4999, 5000};
  for (size_t index = 0; index < 5; ++index) {
    check(command.settings[index] == expected[index], "map each value to its DS register");
  }
}

void rejectsInvalidCommandShapes() {
  const char* frames[] = {
      "", " \t\r\n", "null", "[]", "\"start\"", "{}", "{\"other\":\"start\"}",
      "{\"cmd\":\"ota\"}", "{\"cmd\":\"START\"}", "{\"cmd\":\"starter\"}",
      "{\"cmd\":true}", "{\"cmd\":null}", "{\"cmd\":[\"start\"]}", "{\"cmd\":{\"cmd\":\"start\"}}",
      "{cmd:\"start\"}", "{'cmd':'start'}", "{\"cmd\":\"start\",}", "{\"cmd\" \"start\"}",
      "{\"cmd\":\"start\"", "{\"cmd\":\"start\"}x", "{\"cmd\":\"start\"}\v",
      "{\"cmd\":\"start\"}{\"cmd\":\"stop\"}", "{\"cmd\":\"start\",\"cmd\":\"stop\"}",
      "{\"cmd\":\"stop\",\"cmd\":\"stop\"}", "{\"cmd\":\"start\",\"other\":0}",
      "{\"cmd\":\"start\",\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5},\"cmd\":\"start\"}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5},\"set\":{}}",
      "{\"c\\u006dd\":\"start\"}", "{\"cmd\":\"st\\u0061rt\"}",
  };
  for (const char* frame : frames) {
    expectInvalid(frame, frame, std::strlen(frame));
  }
}

void rejectsIncompleteOrAmbiguousSettings() {
  const char* frames[] = {
      "{\"set\":null}", "{\"set\":[1,2,3,4,5]}", "{\"set\":{}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS4\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5,\"DS5\":6}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5,\"DS6\":6}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS6\":6}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"ds5\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS50\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS\\u0035\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5,}}",
  };
  for (const char* frame : frames) {
    expectInvalid(frame, frame, std::strlen(frame));
  }
}

void rejectsNonIntegerAndOutOfRangeSettings() {
  const char* invalidValues[] = {
      "true", "false", "null", "\"1\"", "[1]", "{\"value\":1}", "1.5", "1.0", "1e0",
      "-1", "-0", "+1", "01", "101", "999999999999999999999999",
  };
  for (const char* value : invalidValues) {
    const std::string frame = std::string("{\"set\":{\"DS1\":") + value +
        ",\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5}}";
    expectInvalid(value, frame.data(), frame.size());
  }
  const char* frames[] = {
      "{\"set\":{\"DS1\":1,\"DS2\":101,\"DS3\":3,\"DS4\":4,\"DS5\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":101,\"DS4\":4,\"DS5\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":5001,\"DS5\":5}}",
      "{\"set\":{\"DS1\":1,\"DS2\":2,\"DS3\":3,\"DS4\":4,\"DS5\":5001}}",
  };
  for (const char* frame : frames) {
    expectInvalid(frame, frame, std::strlen(frame));
  }
}

void consumesExactlyOneBoundedGattWrite() {
  const char raw[] = {'{', '"', 'c', 'm', 'd', '"', ':', '"', 's', 't', 'o', 'p', '"', '}'};
  check(ws::decodeCommand(raw, sizeof(raw)).type == ws::DecodedCommand::Stop,
        "read a non-NUL-terminated span");
  expectInvalid("reject a null buffer", nullptr, 1);
  expectInvalid("reject a zero-length span", raw, 0);
  for (size_t length = 1; length < sizeof(raw); ++length) {
    expectInvalid("reject every truncated prefix", raw, length);
  }
  expectInvalid("do not accumulate a second fragment", raw + 8, sizeof(raw) - 8);

  constexpr char embeddedNul[] = "{\"cmd\":\"stop\"}\0{\"cmd\":\"start\"}";
  expectInvalid("reject a NUL after a valid frame", embeddedNul, sizeof(embeddedNul) - 1);
  constexpr char nulInToken[] = "{\"cmd\":\"st\0op\"}";
  expectInvalid("reject a NUL within a token", nulInToken, sizeof(nulInToken) - 1);

  std::string frame(160 - sizeof(raw), ' ');
  frame.append(raw, sizeof(raw));
  check(ws::decodeCommand(frame.data(), frame.size()).type == ws::DecodedCommand::Stop,
        "accept a valid frame of exactly 160 bytes");
  frame.push_back('\n');
  expectInvalid("reject a frame over 160 bytes", frame.data(), frame.size());
}

}  // namespace

int main() {
  decodesAppCommands();
  decodesSettingsByRegisterNumber();
  rejectsInvalidCommandShapes();
  rejectsIncompleteOrAmbiguousSettings();
  rejectsNonIntegerAndOutOfRangeSettings();
  consumesExactlyOneBoundedGattWrite();
  std::printf("command protocol: %d checks passed\n", checks);
}
