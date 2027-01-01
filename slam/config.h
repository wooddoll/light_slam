// Run configuration: flat key = value pairs.
//
// Every ablation is the same binary with different options (dev_plan 1.3), so all switches live
// here. Sources, later ones override: defaults set in code, a config file (--config), then
// --set key=value on the command line. The effective set is written into each run directory.
//
// File format: one "key = value" per line, '#' starts a comment.
#ifndef LIGHT_SLAM_CONFIG_H
#define LIGHT_SLAM_CONFIG_H

#include <map>
#include <string>
#include <vector>

namespace ls {

class Config {
public:
    // Registers a key with its default and a one-line description. Values set before or after
    // (file, --set) for unknown keys are rejected by check_unknown().
    void declare(const std::string &key, const std::string &def, const std::string &help);

    // Declarative dependency & shadow rules (checked by validate()):
    //   requires(key, dep_key, dep_cond): when key is active (non-zero/non-false/non-none),
    //     dep_key must satisfy dep_cond: "!0" (active), "!val", "val", or "v1|v2".
    //   ignored_when(key, cond_key, cond_val, reason): warns if key != default while cond matches.
    void requires(const std::string &key, const std::string &dep_key, const std::string &dep_cond = "!0");
    void ignored_when(const std::string &key, const std::string &cond_key, const std::string &cond_val,
                      const std::string &reason);

    bool load_file(const std::string &path, std::string *err);  // "key = value" lines, '#' comments, "include FILE"
    bool set(const std::string &kv, std::string *err);  // "key=value"
    bool check_unknown(std::string *err) const;
    bool validate(std::string *err, std::vector<std::string> *warnings = nullptr) const;
    bool is_default(const std::string &key) const;
    bool is_set(const std::string &key) const;

    // num/integer/flag exit(2) with a message on malformed values (no silent 0 / false).
    std::string str(const std::string &key) const;
    double num(const std::string &key) const;
    int integer(const std::string &key) const;  // also accepts the flag() words as 1 / 0
    bool flag(const std::string &key) const;  // 1/true/on/yes, 0/false/off/no

    std::string dump() const;   // "key = value  # help" lines, sorted
    std::string usage() const;

private:
    struct Entry {
        std::string value, def, help;
        bool declared = false, assigned = false;
    };
    struct ReqRule {
        std::string key, dep_key, dep_cond;
    };
    struct WarnRule {
        std::string key, cond_key, cond_val, reason;
    };
    std::map<std::string, Entry> e_;
    std::vector<ReqRule> reqs_;
    std::vector<WarnRule> warns_;
};

}  // namespace ls
#endif
