// Copyright 2026 Delft University of Technology / The Paparazzi Team
//
// This program is free software: you can redistribute it and/or modify it
// under the terms of the GNU General Public License as published by the Free
// Software Foundation, either version 3 of the License, or (at your option)
// any later version.
//
// This program is distributed in the hope that it will be useful, but WITHOUT
// ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
// FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
// more details.
//
// You should have received a copy of the GNU General Public License along
// with this program. If not, see <https://www.gnu.org/licenses/>.

#ifndef H_PROGRAM_OPTIONS
#define H_PROGRAM_OPTIONS

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <vector>

namespace po {

inline void to_lower(std::string &s)
{
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
}

class error : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

namespace detail {

inline bool looks_like_negative_number(const std::string &s)
{
    if (s.size() < 2 || s[0] != '-') {
        return false;
    }
    const unsigned char c1 = static_cast<unsigned char>(s[1]);
    if (std::isdigit(c1)) {
        return true;
    }
    return (s[1] == '.' && s.size() >= 3 && std::isdigit(static_cast<unsigned char>(s[2])));
}

template <typename T>
typename std::enable_if<std::is_same<T, std::string>::value, T>::type
parse_scalar(const std::string &token, const std::string &)
{
    return token;
}

template <typename T>
typename std::enable_if<std::is_same<T, bool>::value, T>::type
parse_scalar(const std::string &token, const std::string &opt_name)
{
    std::string low = token;
    to_lower(low);
    if (low == "1" || low == "true" || low == "yes" || low == "on") {
        return true;
    }
    if (low == "0" || low == "false" || low == "no" || low == "off") {
        return false;
    }
    throw error("invalid boolean value '" + token + "' for option '" + opt_name + "'");
}

template <typename T>
typename std::enable_if<std::is_integral<T>::value && std::is_unsigned<T>::value &&
                            !std::is_same<T, bool>::value,
                        T>::type
parse_scalar(const std::string &token, const std::string &opt_name)
{
    const std::size_t first = token.find_first_not_of(" \t");
    if (first == std::string::npos || token[first] == '-') {
        throw error("invalid unsigned integer '" + token + "' for option '" + opt_name + "'");
    }
    std::size_t pos = 0;
    unsigned long long v = 0;
    try {
        v = std::stoull(token, &pos, 10);
    } catch (const std::exception &) {
        throw error("invalid unsigned integer '" + token + "' for option '" + opt_name + "'");
    }
    if (pos != token.size() || v > static_cast<unsigned long long>(std::numeric_limits<T>::max())) {
        throw error("invalid or out-of-range unsigned integer '" + token + "' for option '" + opt_name + "'");
    }
    return static_cast<T>(v);
}

template <typename T>
typename std::enable_if<std::is_integral<T>::value && std::is_signed<T>::value, T>::type
parse_scalar(const std::string &token, const std::string &opt_name)
{
    if (token.empty()) {
        throw error("empty integer value for option '" + opt_name + "'");
    }
    std::size_t pos = 0;
    long long v = 0;
    try {
        v = std::stoll(token, &pos, 10);
    } catch (const std::exception &) {
        throw error("invalid integer '" + token + "' for option '" + opt_name + "'");
    }
    if (pos != token.size() ||
        v < static_cast<long long>(std::numeric_limits<T>::min()) ||
        v > static_cast<long long>(std::numeric_limits<T>::max())) {
        throw error("invalid or out-of-range integer '" + token + "' for option '" + opt_name + "'");
    }
    return static_cast<T>(v);
}

template <typename T>
typename std::enable_if<std::is_floating_point<T>::value, T>::type
parse_scalar(const std::string &token, const std::string &opt_name)
{
    if (token.empty()) {
        throw error("empty numeric value for option '" + opt_name + "'");
    }
    std::size_t pos = 0;
    long double v = 0.0L;
    try {
        v = std::stold(token, &pos);
    } catch (const std::exception &) {
        throw error("invalid number '" + token + "' for option '" + opt_name + "'");
    }
    if (pos != token.size()) {
        throw error("invalid number '" + token + "' for option '" + opt_name + "'");
    }
    return static_cast<T>(v);
}

template <typename T>
struct value_traits
{
    static constexpr bool is_vector = false;
    static constexpr bool signed_numeric = std::is_signed<T>::value;

    static std::shared_ptr<void> parse(const std::vector<std::string> &tokens,
                                       const std::shared_ptr<void> &,
                                       const std::string &opt_name)
    {
        if (tokens.size() != 1) {
            throw error("option '" + opt_name + "' expects a single value");
        }
        return std::make_shared<T>(parse_scalar<T>(tokens[0], opt_name));
    }
};

template <typename E>
struct value_traits<std::vector<E>>
{
    static constexpr bool is_vector = true;
    static constexpr bool signed_numeric = std::is_signed<E>::value;

    static std::shared_ptr<void> parse(const std::vector<std::string> &tokens,
                                       const std::shared_ptr<void> &existing,
                                       const std::string &opt_name)
    {
        std::vector<E> result;
        if (existing) {
            result = *static_cast<const std::vector<E> *>(existing.get());
        }
        result.reserve(result.size() + tokens.size());
        for (const std::string &tok : tokens) {
            result.push_back(parse_scalar<E>(tok, opt_name));
        }
        return std::make_shared<std::vector<E>>(std::move(result));
    }
};

} // namespace detail

class value_semantic
{
public:
    virtual ~value_semantic() = default;
    virtual bool is_switch() const { return false; }
    virtual bool default_switch_value() const { return false; }
    virtual bool has_default() const { return false; }
    virtual std::shared_ptr<void> make_default() const { return nullptr; }
    virtual bool is_multitoken() const = 0;
    virtual bool is_composing() const = 0;
    virtual bool accepts_negative_number() const = 0;
    virtual const std::type_info &value_type() const = 0;
    virtual std::shared_ptr<void> parse(const std::vector<std::string> &tokens,
                                        const std::shared_ptr<void> &existing,
                                        const std::string &opt_name) const = 0;
};

template <typename T>
class typed_value;

template <typename T>
class typed_value_handle
{
public:
    explicit typed_value_handle(std::shared_ptr<typed_value<T>> ptr) : ptr_(std::move(ptr)) {}
    typed_value<T> *operator->() const { return ptr_.get(); }
    operator std::shared_ptr<value_semantic>() const { return ptr_; }

private:
    std::shared_ptr<typed_value<T>> ptr_;
};

template <typename T>
class typed_value : public value_semantic, public std::enable_shared_from_this<typed_value<T>>
{
public:
    typed_value() : multitoken_(false) {}

    typed_value_handle<T> multitoken()
    {
        multitoken_ = true;
        return typed_value_handle<T>(this->shared_from_this());
    }

    bool is_multitoken() const override { return multitoken_; }
    bool is_composing() const override { return detail::value_traits<T>::is_vector; }
    bool accepts_negative_number() const override { return detail::value_traits<T>::signed_numeric; }
    const std::type_info &value_type() const override { return typeid(T); }

    std::shared_ptr<void> parse(const std::vector<std::string> &tokens,
                                const std::shared_ptr<void> &existing,
                                const std::string &opt_name) const override
    {
        return detail::value_traits<T>::parse(tokens, existing, opt_name);
    }

private:
    bool multitoken_;
};

template <typename T>
typed_value_handle<T> value()
{
    return typed_value_handle<T>(std::make_shared<typed_value<T>>());
}

class bool_switch_semantic : public value_semantic,
                             public std::enable_shared_from_this<bool_switch_semantic>
{
public:
    bool_switch_semantic() : has_default_(true), default_val_(false) {}

    std::shared_ptr<bool_switch_semantic> default_value(bool v)
    {
        has_default_ = true;
        default_val_ = v;
        return this->shared_from_this();
    }

    bool is_switch() const override { return true; }
    bool default_switch_value() const override { return default_val_; }
    bool has_default() const override { return has_default_; }
    std::shared_ptr<void> make_default() const override
    {
        return std::make_shared<bool>(default_val_);
    }

    bool is_multitoken() const override { return false; }
    bool is_composing() const override { return false; }
    bool accepts_negative_number() const override { return false; }
    const std::type_info &value_type() const override { return typeid(bool); }

    std::shared_ptr<void> parse(const std::vector<std::string> &,
                                const std::shared_ptr<void> &,
                                const std::string &) const override
    {
        return std::make_shared<bool>(true);
    }

private:
    bool has_default_;
    bool default_val_;
};

class bool_switch_handle
{
public:
    explicit bool_switch_handle(std::shared_ptr<bool_switch_semantic> ptr) : ptr_(std::move(ptr)) {}
    bool_switch_semantic *operator->() const { return ptr_.get(); }
    operator std::shared_ptr<value_semantic>() const { return ptr_; }

private:
    std::shared_ptr<bool_switch_semantic> ptr_;
};

inline bool_switch_handle bool_switch()
{
    return bool_switch_handle(std::make_shared<bool_switch_semantic>());
}

class variable_value
{
public:
    variable_value() : held_(nullptr), type_(nullptr) {}
    variable_value(std::shared_ptr<void> held, const std::type_info &type)
        : held_(std::move(held)), type_(&type)
    {
    }

    bool empty() const { return !held_; }

    template <typename T>
    const T &as() const
    {
        if (!held_ || *type_ != typeid(T)) {
            throw error("type mismatch when reading option value");
        }
        return *static_cast<const T *>(held_.get());
    }

    const std::shared_ptr<void> &raw() const { return held_; }

private:
    std::shared_ptr<void> held_;
    const std::type_info *type_;
};

class variables_map
{
public:
    std::size_t count(const std::string &name) const { return values_.count(name); }

    const variable_value &operator[](const std::string &name) const
    {
        auto it = values_.find(name);
        if (it == values_.end()) {
            static const variable_value empty_val;
            return empty_val;
        }
        return it->second;
    }

    void set(const std::string &name, variable_value val) { values_[name] = std::move(val); }

    const std::map<std::string, variable_value> &entries() const { return values_; }

private:
    std::map<std::string, variable_value> values_;
};

struct option_entry
{
    std::string canonical_name;
    std::string short_alias;
    std::string description;
    std::shared_ptr<value_semantic> semantic;
};

class options_description;

class options_description_easy_init
{
public:
    explicit options_description_easy_init(options_description *owner) : owner_(owner) {}

    options_description_easy_init &operator()(const char *spec, const char *description);
    options_description_easy_init &operator()(const char *spec,
                                              std::shared_ptr<value_semantic> semantic,
                                              const char *description);

private:
    options_description *owner_;
};

class options_description
{
public:
    explicit options_description(const std::string &caption = "") : caption_(caption) {}

    options_description_easy_init add_options() { return options_description_easy_init(this); }

    void add_entry(const std::string &spec,
                   std::shared_ptr<value_semantic> semantic,
                   const std::string &description)
    {
        option_entry entry;
        const std::size_t comma = spec.find(',');
        if (comma == std::string::npos) {
            entry.canonical_name = spec;
        } else {
            entry.canonical_name = spec.substr(0, comma);
            entry.short_alias = spec.substr(comma + 1);
        }
        entry.description = description;
        entry.semantic = std::move(semantic);

        const std::size_t idx = entries_.size();
        entries_.push_back(entry);

        flag_to_index_["--" + entry.canonical_name] = idx;
        if (!entry.short_alias.empty()) {
            flag_to_index_["-" + entry.short_alias] = idx;
            if (entry.short_alias.size() > 1) {
                flag_to_index_["--" + entry.short_alias] = idx;
                const std::string single_char_flag = std::string("-") + entry.short_alias[0];
                if (flag_to_index_.find(single_char_flag) == flag_to_index_.end()) {
                    flag_to_index_[single_char_flag] = idx;
                }
            }
        }
    }

    const std::vector<option_entry> &entries() const { return entries_; }

    const option_entry *find_flag(const std::string &flag) const
    {
        auto it = flag_to_index_.find(flag);
        if (it == flag_to_index_.end()) {
            return nullptr;
        }
        return &entries_[it->second];
    }

    friend std::ostream &operator<<(std::ostream &os, const options_description &desc)
    {
        if (!desc.caption_.empty()) {
            os << desc.caption_ << ":\n";
        }
        constexpr std::size_t col_width = 34;
        for (const option_entry &e : desc.entries_) {
            std::string left = "  ";
            if (!e.short_alias.empty()) {
                left += "-" + e.short_alias + " [ --" + e.canonical_name + " ]";
            } else {
                left += "--" + e.canonical_name;
            }
            if (e.semantic && !e.semantic->is_switch()) {
                left += " arg";
            }
            os << left;
            if (left.size() + 2 <= col_width) {
                os << std::string(col_width - left.size(), ' ');
            } else {
                os << "\n" << std::string(col_width, ' ');
            }
            os << e.description << "\n";
        }
        return os;
    }

private:
    std::string caption_;
    std::vector<option_entry> entries_;
    std::map<std::string, std::size_t> flag_to_index_;
};

inline options_description_easy_init &
options_description_easy_init::operator()(const char *spec, const char *description)
{
    owner_->add_entry(spec, nullptr, description);
    return *this;
}

inline options_description_easy_init &
options_description_easy_init::operator()(const char *spec,
                                          std::shared_ptr<value_semantic> semantic,
                                          const char *description)
{
    owner_->add_entry(spec, std::move(semantic), description);
    return *this;
}

struct parsed_options
{
    variables_map values;
};

inline parsed_options parse_command_line(int argc,
                                         const char *const argv[],
                                         const options_description &desc)
{
    parsed_options out;
    for (const option_entry &e : desc.entries()) {
        if (e.semantic && e.semantic->has_default()) {
            out.values.set(e.canonical_name,
                           variable_value(e.semantic->make_default(), e.semantic->value_type()));
        }
    }

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i] ? argv[i] : "";
        if (arg == "--") {
            break;
        }
        if (arg.empty() || arg[0] != '-' || arg == "-") {
            throw error("unrecognized argument '" + arg + "'");
        }

        std::string flag = arg;
        std::string inline_val;
        bool has_inline_val = false;
        const std::size_t eq = arg.find('=');
        if (eq != std::string::npos) {
            flag = arg.substr(0, eq);
            inline_val = arg.substr(eq + 1);
            has_inline_val = true;
        }

        const option_entry *opt = desc.find_flag(flag);
        if (!opt) {
            throw error("unrecognized option '" + flag + "'");
        }

        if (!opt->semantic || opt->semantic->is_switch()) {
            if (has_inline_val) {
                throw error("option '" + flag + "' does not take an argument");
            }
            out.values.set(opt->canonical_name,
                           variable_value(std::make_shared<bool>(true), typeid(bool)));
            continue;
        }

        std::vector<std::string> tokens;
        if (!opt->semantic->is_multitoken()) {
            if (!opt->semantic->is_composing() && out.values.count(opt->canonical_name) > 0) {
                throw error("option '--" + opt->canonical_name + "' cannot be specified more than once");
            }
            if (has_inline_val) {
                tokens.push_back(inline_val);
            } else if (i + 1 < argc) {
                tokens.push_back(argv[++i]);
            } else {
                throw error("option '" + flag + "' requires an argument");
            }
        } else {
            if (has_inline_val) {
                tokens.push_back(inline_val);
            }
            while (i + 1 < argc) {
                const std::string next = argv[i + 1] ? argv[i + 1] : "";
                if (!next.empty() && next[0] == '-') {
                    const std::size_t next_eq = next.find('=');
                    const std::string next_flag =
                        (next_eq == std::string::npos) ? next : next.substr(0, next_eq);
                    if (desc.find_flag(next_flag) != nullptr) {
                        break;
                    }
                    if (!(opt->semantic->accepts_negative_number() &&
                          detail::looks_like_negative_number(next))) {
                        break;
                    }
                }
                tokens.push_back(next);
                ++i;
            }
            if (tokens.empty()) {
                throw error("option '" + flag + "' requires at least one argument");
            }
        }

        const std::shared_ptr<void> existing =
            out.values.count(opt->canonical_name) ? out.values[opt->canonical_name].raw() : nullptr;
        std::shared_ptr<void> parsed =
            opt->semantic->parse(tokens, existing, "--" + opt->canonical_name);
        out.values.set(opt->canonical_name,
                       variable_value(std::move(parsed), opt->semantic->value_type()));
    }

    return out;
}

inline void store(const parsed_options &parsed, variables_map &vm)
{
    for (const auto &kv : parsed.values.entries()) {
        vm.set(kv.first, kv.second);
    }
}

inline void notify(variables_map &) {}

} // namespace po

#endif // H_PROGRAM_OPTIONS
