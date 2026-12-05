// A small JSON parser, enough for the game's messages.
//   json::Value v = json::parse(line);
//   v["cars"].arr[0]["x"].num
// Missing keys give an empty Value (num 0, str "", arr and obj empty) instead of throwing.
#pragma once

#include <cstdlib>
#include <map>
#include <string>
#include <vector>

namespace json {

struct Value {
    enum Kind { Null, Bool, Number, String, Array, Object } kind = Null;
    double num = 0;
    bool boolean = false;
    std::string str;
    std::vector<Value> arr;
    std::map<std::string, Value> obj;

    const Value& operator[](const std::string& key) const {
        static const Value empty;
        auto it = obj.find(key);
        return it == obj.end() ? empty : it->second;
    }
};

class Parser {
  public:
    explicit Parser(const std::string& s) : s(s) {}

    Value value() {
        ws();
        Value v;
        if (i >= s.size()) return v;
        char c = s[i];
        if (c == '{') {
            v.kind = Value::Object;
            i++;
            ws();
            if (peek('}')) return v;
            do {
                ws();
                std::string key = string();
                ws();
                i++;  // ':'
                v.obj[key] = value();
                ws();
            } while (s[i++] == ',');
        } else if (c == '[') {
            v.kind = Value::Array;
            i++;
            ws();
            if (peek(']')) return v;
            do v.arr.push_back(value());
            while (ws(), s[i++] == ',');
        } else if (c == '"') {
            v.kind = Value::String;
            v.str = string();
        } else if (c == 't' || c == 'f') {
            v.kind = Value::Bool;
            v.boolean = c == 't';
            i += v.boolean ? 4 : 5;
        } else if (c == 'n') {
            i += 4;
        } else {
            v.kind = Value::Number;
            char* end;
            v.num = std::strtod(s.c_str() + i, &end);
            i = end - s.c_str();
        }
        return v;
    }

  private:
    const std::string& s;
    size_t i = 0;

    void ws() {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) i++;
    }
    bool peek(char c) {
        if (s[i] != c) return false;
        i++;
        return true;
    }
    std::string string() {
        std::string out;
        i++;  // opening quote
        while (i < s.size() && s[i] != '"') {
            if (s[i] == '\\') {
                i++;
                char e = s[i];
                out += e == 'n' ? '\n' : e == 't' ? '\t' : e == 'u' ? (i += 4, '?') : e;
            } else {
                out += s[i];
            }
            i++;
        }
        i++;  // closing quote
        return out;
    }
};

inline Value parse(const std::string& s) { return Parser(s).value(); }

}  // namespace json
