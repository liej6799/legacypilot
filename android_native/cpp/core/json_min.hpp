#pragma once

#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace lp {

// Minimal, fast C++23 JSON parser specifically supporting Thneed's latin-1 binary strings.
// Preserves raw 0x80..0xFF bytes verbatim and decodes \u00XX escapes to single bytes (0x00..0xFF)
// so 8-byte cl_mem IDs and 4-byte scalar kernel args round-trip cleanly from Python json.dumps.
class JsonValue {
 public:
  using Array = std::vector<JsonValue>;
  using Object = std::map<std::string, JsonValue, std::less<>>;
  using Storage = std::variant<std::nullptr_t, bool, int64_t, double, std::string, Array, Object>;

  JsonValue() : data_(nullptr) {}
  explicit JsonValue(std::nullptr_t) : data_(nullptr) {}
  explicit JsonValue(bool b) : data_(b) {}
  explicit JsonValue(int64_t i) : data_(i) {}
  explicit JsonValue(double d) : data_(d) {}
  explicit JsonValue(std::string s) : data_(std::move(s)) {}
  explicit JsonValue(Array a) : data_(std::move(a)) {}
  explicit JsonValue(Object o) : data_(std::move(o)) {}

  bool is_null() const noexcept { return std::holds_alternative<std::nullptr_t>(data_); }
  bool is_bool() const noexcept { return std::holds_alternative<bool>(data_); }
  bool is_int() const noexcept { return std::holds_alternative<int64_t>(data_); }
  bool is_double() const noexcept { return std::holds_alternative<double>(data_); }
  bool is_string() const noexcept { return std::holds_alternative<std::string>(data_); }
  bool is_array() const noexcept { return std::holds_alternative<Array>(data_); }
  bool is_object() const noexcept { return std::holds_alternative<Object>(data_); }

  bool as_bool(bool def = false) const noexcept {
    if (auto* p = std::get_if<bool>(&data_)) return *p;
    return def;
  }

  int64_t as_int(int64_t def = 0) const noexcept {
    if (auto* p = std::get_if<int64_t>(&data_)) return *p;
    if (auto* d = std::get_if<double>(&data_)) return static_cast<int64_t>(*d);
    return def;
  }

  const std::string& as_string() const noexcept {
    static const std::string kEmpty;
    if (auto* p = std::get_if<std::string>(&data_)) return *p;
    return kEmpty;
  }

  const Array& as_array() const noexcept {
    static const Array kEmpty;
    if (auto* p = std::get_if<Array>(&data_)) return *p;
    return kEmpty;
  }

  const Object& as_object() const noexcept {
    static const Object kEmpty;
    if (auto* p = std::get_if<Object>(&data_)) return *p;
    return kEmpty;
  }

  const JsonValue& operator[](std::string_view key) const noexcept {
    static const JsonValue kNull;
    if (auto* o = std::get_if<Object>(&data_)) {
      auto it = o->find(key);
      if (it != o->end()) return it->second;
    }
    return kNull;
  }

  bool contains(std::string_view key) const noexcept {
    if (auto* o = std::get_if<Object>(&data_)) {
      return o->find(key) != o->end();
    }
    return false;
  }

  static JsonValue parse(std::string_view input, std::string& err) {
    Parser p{input, 0, err};
    JsonValue v = p.parse_value();
    return v;
  }

 private:
  struct Parser {
    std::string_view s;
    size_t pos = 0;
    std::string& err;

    void skip_ws() noexcept {
      while (pos < s.size()) {
        const unsigned char c = static_cast<unsigned char>(s[pos]);
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
          ++pos;
        } else {
          break;
        }
      }
    }

    static int hex_val(char c) noexcept {
      if (c >= '0' && c <= '9') return c - '0';
      if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
      if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
      return -1;
    }

    std::string parse_string() {
      ++pos;  // skip opening '"'
      std::string out;
      while (pos < s.size()) {
        const char c = s[pos++];
        if (c == '"') {
          return out;
        }
        if (c == '\\') {
          if (pos >= s.size()) {
            err = "unexpected EOF in string escape";
            return out;
          }
          const char esc = s[pos++];
          switch (esc) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
              if (pos + 4 > s.size()) {
                err = "truncated \\u escape";
                return out;
              }
              uint32_t cp = 0;
              for (int i = 0; i < 4; ++i) {
                const int hv = hex_val(s[pos++]);
                if (hv < 0) {
                  err = "invalid hex in \\u escape";
                  return out;
                }
                cp = (cp << 4) | static_cast<uint32_t>(hv);
              }
              // Thneed encodes binary bytes (0x00..0xFF) as latin-1 codepoints \u00XX
              if (cp <= 0xFFu) {
                out.push_back(static_cast<char>(cp & 0xFFu));
              } else if (cp <= 0x7FFu) {
                out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
                out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
              } else {
                out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
                out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
                out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
              }
              break;
            }
            default:
              out.push_back(esc);
              break;
          }
        } else {
          out.push_back(c);
        }
      }
      err = "unterminated string";
      return out;
    }

    JsonValue parse_number() {
      const size_t start = pos;
      bool is_float = false;
      if (pos < s.size() && (s[pos] == '-' || s[pos] == '+')) ++pos;
      while (pos < s.size() && std::isdigit(static_cast<unsigned char>(s[pos]))) ++pos;
      if (pos < s.size() && s[pos] == '.') {
        is_float = true;
        ++pos;
        while (pos < s.size() && std::isdigit(static_cast<unsigned char>(s[pos]))) ++pos;
      }
      if (pos < s.size() && (s[pos] == 'e' || s[pos] == 'E')) {
        is_float = true;
        ++pos;
        if (pos < s.size() && (s[pos] == '-' || s[pos] == '+')) ++pos;
        while (pos < s.size() && std::isdigit(static_cast<unsigned char>(s[pos]))) ++pos;
      }
      const std::string token(s.substr(start, pos - start));
      if (is_float) {
        return JsonValue(std::strtod(token.c_str(), nullptr));
      }
      return JsonValue(static_cast<int64_t>(std::strtoll(token.c_str(), nullptr, 10)));
    }

    JsonValue parse_array() {
      ++pos;  // '['
      Array arr;
      skip_ws();
      if (pos < s.size() && s[pos] == ']') {
        ++pos;
        return JsonValue(std::move(arr));
      }
      while (pos < s.size() && err.empty()) {
        arr.push_back(parse_value());
        skip_ws();
        if (pos < s.size() && s[pos] == ',') {
          ++pos;
          continue;
        }
        if (pos < s.size() && s[pos] == ']') {
          ++pos;
          return JsonValue(std::move(arr));
        }
        err = "expected ',' or ']' in array";
        break;
      }
      return JsonValue(std::move(arr));
    }

    JsonValue parse_object() {
      ++pos;  // '{'
      Object obj;
      skip_ws();
      if (pos < s.size() && s[pos] == '}') {
        ++pos;
        return JsonValue(std::move(obj));
      }
      while (pos < s.size() && err.empty()) {
        skip_ws();
        if (pos >= s.size() || s[pos] != '"') {
          err = "expected string key in object";
          break;
        }
        std::string key = parse_string();
        skip_ws();
        if (pos >= s.size() || s[pos] != ':') {
          err = "expected ':' after key";
          break;
        }
        ++pos;
        JsonValue val = parse_value();
        obj.emplace(std::move(key), std::move(val));
        skip_ws();
        if (pos < s.size() && s[pos] == ',') {
          ++pos;
          continue;
        }
        if (pos < s.size() && s[pos] == '}') {
          ++pos;
          return JsonValue(std::move(obj));
        }
        err = "expected ',' or '}' in object";
        break;
      }
      return JsonValue(std::move(obj));
    }

    JsonValue parse_value() {
      skip_ws();
      if (pos >= s.size()) {
        err = "unexpected EOF";
        return JsonValue{};
      }
      const char c = s[pos];
      if (c == '"') return JsonValue(parse_string());
      if (c == '[') return parse_array();
      if (c == '{') return parse_object();
      if (c == 't' && s.substr(pos, 4) == "true") {
        pos += 4;
        return JsonValue(true);
      }
      if (c == 'f' && s.substr(pos, 5) == "false") {
        pos += 5;
        return JsonValue(false);
      }
      if (c == 'n' && s.substr(pos, 4) == "null") {
        pos += 4;
        return JsonValue(nullptr);
      }
      if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
        return parse_number();
      }
      err = std::string("unexpected character: ") + c;
      return JsonValue{};
    }
  };

  Storage data_;
};

}  // namespace lp
