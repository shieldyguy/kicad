// json.h: a small JSON value, parser and writer (objects keep their key order).
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace js {

struct Value {
    enum Kind { NUL, BOOL, NUM, STR, ARR, OBJ } k = NUL;
    bool b = false;
    double n = 0;
    std::string s;
    std::vector<Value> a;
    std::vector<std::pair<std::string, Value>> o;

    Value() {}
    Value(std::nullptr_t) {}
    Value(bool v) : k(BOOL), b(v) {}
    Value(double v) : k(NUM), n(v) {}
    Value(int v) : k(NUM), n(v) {}
    Value(long v) : k(NUM), n((double)v) {}
    Value(long long v) : k(NUM), n((double)v) {}
    Value(size_t v) : k(NUM), n((double)v) {}
    Value(const char *v) : k(STR), s(v) {}
    Value(const std::string &v) : k(STR), s(v) {}
    static Value array() { Value v; v.k = ARR; return v; }
    static Value object() { Value v; v.k = OBJ; return v; }

    bool is_null() const { return k == NUL; }
    bool has(const std::string &key) const {
        if (k != OBJ) return false;
        for (auto &p : o) if (p.first == key) return true;
        return false;
    }
    const Value &operator[](const std::string &key) const {
        static const Value nul;
        if (k != OBJ) return nul;
        for (auto &p : o) if (p.first == key) return p.second;
        return nul;
    }
    Value &set(const std::string &key, Value v) {
        if (k == NUL) k = OBJ;
        for (auto &p : o) if (p.first == key) { p.second = std::move(v); return p.second; }
        o.emplace_back(key, std::move(v)); return o.back().second;
    }
    const Value &operator[](size_t i) const { return a[i]; }
    void push(Value v) { if (k == NUL) k = ARR; a.push_back(std::move(v)); }
    size_t size() const { return k == ARR ? a.size() : k == OBJ ? o.size() : 0; }
    double num(double dflt = 0) const { return k == NUM ? n : k == BOOL ? (b ? 1 : 0) : dflt; }
    bool boolean(bool dflt = false) const { return k == BOOL ? b : k == NUM ? n != 0 : dflt; }
    const std::string &str() const { return s; }
};

struct Parser {
    const char *p, *e;
    explicit Parser(const std::string &t) : p(t.data()), e(t.data() + t.size()) {}
    [[noreturn]] void fail(const char *m) { throw std::runtime_error(std::string("json: ") + m); }
    void ws() { while (p < e && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) ++p; }
    Value parse() { ws(); Value v = val(); ws(); return v; }
    Value val() {
        ws();
        if (p >= e) fail("end of input");
        char c = *p;
        if (c == '{') {
            ++p; Value v = Value::object(); ws();
            if (p < e && *p == '}') { ++p; return v; }
            for (;;) {
                ws(); std::string key = strv(); ws();
                if (p >= e || *p != ':') fail("expected :");
                ++p; v.o.emplace_back(key, val()); ws();
                if (p < e && *p == ',') { ++p; continue; }
                if (p < e && *p == '}') { ++p; return v; }
                fail("expected , or }");
            }
        }
        if (c == '[') {
            ++p; Value v = Value::array(); ws();
            if (p < e && *p == ']') { ++p; return v; }
            for (;;) {
                v.a.push_back(val()); ws();
                if (p < e && *p == ',') { ++p; continue; }
                if (p < e && *p == ']') { ++p; return v; }
                fail("expected , or ]");
            }
        }
        if (c == '"') return Value(strv());
        if (!strncmp(p, "true", 4)) { p += 4; return Value(true); }
        if (!strncmp(p, "false", 5)) { p += 5; return Value(false); }
        if (!strncmp(p, "null", 4)) { p += 4; return Value(); }
        char *end; double d = strtod(p, &end);
        if (end == p) fail("bad value");
        p = end; return Value(d);
    }
    std::string strv() {
        if (p >= e || *p != '"') fail("expected string");
        ++p; std::string out;
        while (p < e && *p != '"') {
            if (*p == '\\') {
                ++p; char c = *p++;
                switch (c) {
                    case 'n': out += '\n'; break; case 't': out += '\t'; break; case 'r': out += '\r'; break;
                    case 'b': out += '\b'; break; case 'f': out += '\f'; break;
                    case 'u': {
                        unsigned cp = (unsigned)strtoul(std::string(p, p + 4).c_str(), nullptr, 16); p += 4;
                        if (cp < 0x80) out += (char)cp;
                        else if (cp < 0x800) { out += (char)(0xC0 | (cp >> 6)); out += (char)(0x80 | (cp & 0x3F)); }
                        else { out += (char)(0xE0 | (cp >> 12)); out += (char)(0x80 | ((cp >> 6) & 0x3F)); out += (char)(0x80 | (cp & 0x3F)); }
                        break;
                    }
                    default: out += c;
                }
            } else out += *p++;
        }
        if (p >= e) fail("unterminated string");
        ++p; return out;
    }
};

inline Value parse(const std::string &t) { return Parser(t).parse(); }

inline void esc(std::string &out, const std::string &s) {
    out += '"';
    for (unsigned char c : s) {
        if (c == '"') out += "\\\"";
        else if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); out += b; }
        else out += (char)c;
    }
    out += '"';
}

inline void num(std::string &out, double d, bool exact = false) {
    if (d != d || d > 1e300 || d < -1e300) { out += "null"; return; }
    if (d == (double)(long long)d && d > -1e15 && d < 1e15) { char b[32]; snprintf(b, sizeof b, "%lld", (long long)d); out += b; return; }
    char b[40]; snprintf(b, sizeof b, exact ? "%.17g" : "%.10g", d); out += b;   // (exact: every double read back to the same bits)
}

inline void write(std::string &out, const Value &v, int ind = -1, int depth = 0, bool exact = false) {
    auto nl = [&](int d) { if (ind >= 0) { out += '\n'; out.append((size_t)(ind * d), ' '); } };
    switch (v.k) {
        case Value::NUL: out += "null"; break;
        case Value::BOOL: out += v.b ? "true" : "false"; break;
        case Value::NUM: num(out, v.n, exact); break;
        case Value::STR: esc(out, v.s); break;
        case Value::ARR: {
            // arrays of numbers stay on one line
            bool flat = true;
            for (auto &x : v.a) if (x.k == Value::ARR || x.k == Value::OBJ) { flat = false; break; }
            out += '[';
            for (size_t i = 0; i < v.a.size(); ++i) {
                if (i) out += ',';
                if (!flat) nl(depth + 1);
                write(out, v.a[i], ind, depth + 1, exact);
            }
            if (!flat && !v.a.empty()) nl(depth);
            out += ']';
            break;
        }
        case Value::OBJ: {
            out += '{';
            for (size_t i = 0; i < v.o.size(); ++i) {
                if (i) out += ',';
                nl(depth + 1); esc(out, v.o[i].first); out += ind >= 0 ? ": " : ":";
                write(out, v.o[i].second, ind, depth + 1, exact);
            }
            if (!v.o.empty()) nl(depth);
            out += '}';
            break;
        }
    }
}
inline std::string dump(const Value &v, int ind = -1) { std::string s; write(s, v, ind); return s; }
inline std::string dump_exact(const Value &v, int ind = -1) { std::string s; write(s, v, ind, 0, true); return s; }

}  // namespace js
