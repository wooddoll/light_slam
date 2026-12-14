#include "config.h"

#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace ls {
namespace {
std::string trim(const std::string &s)
{
    const size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    const size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}
}  // namespace

void Config::declare(const std::string &key, const std::string &def, const std::string &help)
{
    Entry &x = e_[key];
    if (!x.declared && x.value.empty()) x.value = def;
    x.def = def;
    x.help = help;
    x.declared = true;
}

bool Config::load_file(const std::string &path, std::string *err)
{
    std::ifstream f(path);
    if (!f) {
        *err = "cannot open config " + path;
        return false;
    }
    std::string line;
    int n = 0;
    while (std::getline(f, line)) {
        n++;
        const size_t h = line.find('#');
        if (h != std::string::npos) line.resize(h);
        line = trim(line);
        if (line.empty()) continue;
        // "include FILE": another config read in place, relative to this file's directory
        if (line.rfind("include ", 0) == 0) {
            std::string inc = trim(line.substr(8));
            const size_t d = path.find_last_of('/');
            if (!inc.empty() && inc[0] != '/' && d != std::string::npos) inc = path.substr(0, d + 1) + inc;
            if (!load_file(inc, err)) {
                *err = path + ":" + std::to_string(n) + ": " + *err;
                return false;
            }
            continue;
        }
        if (!set(line, err)) {
            *err = path + ":" + std::to_string(n) + ": " + *err;
            return false;
        }
    }
    return true;
}

bool Config::set(const std::string &kv, std::string *err)
{
    const size_t p = kv.find('=');
    if (p == std::string::npos) {
        *err = "expected key=value, got '" + kv + "'";
        return false;
    }
    const std::string k = trim(kv.substr(0, p)), v = trim(kv.substr(p + 1));
    if (k.empty()) {
        *err = "empty key in '" + kv + "'";
        return false;
    }
    e_[k].value = v;
    return true;
}

bool Config::check_unknown(std::string *err) const
{
    for (const auto &x : e_)
        if (!x.second.declared) {
            *err = "unknown option '" + x.first + "'";
            return false;
        }
    return true;
}

std::string Config::str(const std::string &key) const
{
    auto it = e_.find(key);
    if (it == e_.end() || !it->second.declared) {
        std::fprintf(stderr, "config: undeclared key '%s'\n", key.c_str());
        std::abort();
    }
    return it->second.value;
}

namespace {
[[noreturn]] void bad_value(const std::string &key, const std::string &v, const char *want)
{
    std::fprintf(stderr, "config: option '%s' = '%s' is not %s\n", key.c_str(), v.c_str(), want);
    std::exit(2);
}
}  // namespace

double Config::num(const std::string &key) const
{
    const std::string v = str(key);
    char *end = nullptr;
    errno = 0;
    const double x = std::strtod(v.c_str(), &end);
    if (v.empty() || *end != '\0' || errno == ERANGE) bad_value(key, v, "a number");
    return x;
}

// Many on/off switches are read as integer() != 0, so the flag() words map to 1 / 0 here too.
int Config::integer(const std::string &key) const
{
    const std::string v = str(key);
    if (v == "true" || v == "on" || v == "yes") return 1;
    if (v == "false" || v == "off" || v == "no") return 0;
    char *end = nullptr;
    errno = 0;
    const long x = std::strtol(v.c_str(), &end, 10);
    if (v.empty() || *end != '\0' || errno == ERANGE || x < INT_MIN || x > INT_MAX) bad_value(key, v, "an integer");
    return (int)x;
}

bool Config::flag(const std::string &key) const
{
    const std::string v = str(key);
    if (v == "1" || v == "true" || v == "on" || v == "yes") return true;
    if (v == "0" || v == "false" || v == "off" || v == "no") return false;
    bad_value(key, v, "a boolean");
}

std::string Config::dump() const
{
    std::ostringstream o;
    for (const auto &x : e_) o << x.first << " = " << x.second.value << (x.second.value != x.second.def ? "  # (default " + x.second.def + ")" : "") << "\n";
    return o.str();
}

std::string Config::usage() const
{
    std::ostringstream o;
    for (const auto &x : e_) o << "  " << x.first << " (" << x.second.def << "): " << x.second.help << "\n";
    return o.str();
}

}  // namespace ls
