#include "tag_config.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <type_traits>

#include <yajl_parse.h>

namespace {

enum class State { Start, TopMap, TagsKey, InArray, InEntry, EntryValue, Done };

struct ParseContext {
    State state = State::Start;
    bool have_tags = false;
    std::string error;
    std::string key;
    TagEntry entry;
    bool have_id = false;
    bool have_size = false;
    bool have_family = false;
    bool have_name = false;
    size_t index = 0;
    std::map<std::pair<std::string, int>, TagEntry> entries;

    int fail(const std::string& msg) {
        error = msg;
        return 0;
    }

    std::string where() const { return "tags[" + std::to_string(index) + "]"; }

    int unexpected(const char* what) {
        if (state == State::EntryValue) {
            return fail(where() + ": wrong type for \"" + key + "\"");
        }
        return fail(std::string("unexpected ") + what);
    }
};

ParseContext& ctx_of(void* ctx) { return *static_cast<ParseContext*>(ctx); }

int on_null(void* ctx) { return ctx_of(ctx).unexpected("null"); }

int on_boolean(void* ctx, int) { return ctx_of(ctx).unexpected("boolean"); }

int on_integer(void* ctx, long long value) {
    auto& c = ctx_of(ctx);
    if (c.state != State::EntryValue) {
        return c.unexpected("number");
    }
    if (c.key == "id") {
        if (value < 0 || value > INT_MAX) {
            return c.fail(c.where() + ": \"id\" must be an integer >= 0");
        }
        c.entry.id = static_cast<int>(value);
    } else if (c.key == "size") {
        c.entry.size = static_cast<double>(value);
    } else {
        return c.unexpected("number");
    }
    c.state = State::InEntry;
    return 1;
}

int on_double(void* ctx, double value) {
    auto& c = ctx_of(ctx);
    if (c.state != State::EntryValue || c.key != "size") {
        return c.unexpected("number");
    }
    c.entry.size = value;
    c.state = State::InEntry;
    return 1;
}

int on_string(void* ctx, const unsigned char* str, size_t len) {
    auto& c = ctx_of(ctx);
    if (c.state != State::EntryValue) {
        return c.unexpected("string");
    }
    std::string value(reinterpret_cast<const char*>(str), len);
    if (c.key == "family") {
        if (std::find(TAG_FAMILIES.begin(), TAG_FAMILIES.end(), value) == TAG_FAMILIES.end()) {
            return c.fail(c.where() + ": unknown family \"" + value + "\"");
        }
        c.entry.family = value;
    } else if (c.key == "name") {
        c.entry.name = value;
    } else {
        return c.unexpected("string");
    }
    c.state = State::InEntry;
    return 1;
}

int on_start_map(void* ctx) {
    auto& c = ctx_of(ctx);
    if (c.state == State::Start) {
        c.state = State::TopMap;
        return 1;
    }
    if (c.state == State::InArray) {
        c.entry = TagEntry{};
        c.have_id = c.have_size = c.have_family = c.have_name = false;
        c.state = State::InEntry;
        return 1;
    }
    return c.unexpected("object");
}

int on_map_key(void* ctx, const unsigned char* str, size_t len) {
    auto& c = ctx_of(ctx);
    std::string key(reinterpret_cast<const char*>(str), len);
    if (c.state == State::TopMap) {
        if (key != "tags") {
            return c.fail("unknown key \"" + key + "\"");
        }
        if (c.have_tags) {
            return c.fail("duplicate key \"tags\"");
        }
        c.state = State::TagsKey;
        return 1;
    }
    if (c.state != State::InEntry) {
        return c.unexpected("key");
    }
    bool* seen = nullptr;
    if (key == "id") {
        seen = &c.have_id;
    } else if (key == "size") {
        seen = &c.have_size;
    } else if (key == "family") {
        seen = &c.have_family;
    } else if (key == "name") {
        seen = &c.have_name;
    } else {
        return c.fail(c.where() + ": unknown key \"" + key + "\"");
    }
    if (*seen) {
        return c.fail(c.where() + ": duplicate key \"" + key + "\"");
    }
    *seen = true;
    c.key = key;
    c.state = State::EntryValue;
    return 1;
}

int on_end_map(void* ctx) {
    auto& c = ctx_of(ctx);
    if (c.state == State::TopMap) {
        if (!c.have_tags) {
            return c.fail("missing key \"tags\"");
        }
        c.state = State::Done;
        return 1;
    }
    if (c.state != State::InEntry) {
        return c.unexpected("end of object");
    }
    if (!c.have_id) {
        return c.fail(c.where() + ": missing \"id\"");
    }
    if (!c.have_size) {
        return c.fail(c.where() + ": missing \"size\"");
    }
    if (!std::isfinite(c.entry.size) || c.entry.size <= 0.0) {
        return c.fail(c.where() + ": \"size\" must be > 0");
    }
    auto key = std::make_pair(c.entry.family, c.entry.id);
    if (!c.entries.emplace(key, c.entry).second) {
        return c.fail(c.where() + ": duplicate (family, id) = (\"" + c.entry.family + "\", " +
                      std::to_string(c.entry.id) + ")");
    }
    c.index++;
    c.state = State::InArray;
    return 1;
}

int on_start_array(void* ctx) {
    auto& c = ctx_of(ctx);
    if (c.state != State::TagsKey) {
        return c.unexpected("array");
    }
    c.state = State::InArray;
    return 1;
}

int on_end_array(void* ctx) {
    auto& c = ctx_of(ctx);
    if (c.state != State::InArray) {
        return c.unexpected("end of array");
    }
    c.have_tags = true;
    c.state = State::TopMap;
    return 1;
}

constexpr yajl_callbacks CALLBACKS = {
    on_null,      on_boolean, on_integer, on_double,      nullptr,      on_string,
    on_start_map, on_map_key, on_end_map, on_start_array, on_end_array,
};

} // namespace

std::pair<std::optional<TagTable>, std::string> TagTable::parse(std::string_view json) {
    ParseContext ctx;
    std::unique_ptr<std::remove_pointer_t<yajl_handle>, decltype(&yajl_free)> handle(
        yajl_alloc(&CALLBACKS, nullptr, &ctx), yajl_free);
    if (!handle) {
        return {std::nullopt, "yajl_alloc failed"};
    }

    const auto* text = reinterpret_cast<const unsigned char*>(json.data());
    yajl_status status = yajl_parse(handle.get(), text, json.size());
    if (status == yajl_status_ok) {
        status = yajl_complete_parse(handle.get());
    }
    if (status == yajl_status_client_canceled) {
        return {std::nullopt, ctx.error};
    }
    if (status != yajl_status_ok) {
        unsigned char* err = yajl_get_error(handle.get(), 0, text, json.size());
        if (!err) {
            return {std::nullopt, "parse error"};
        }
        std::string msg = reinterpret_cast<const char*>(err);
        yajl_free_error(handle.get(), err);
        msg.erase(msg.find_last_not_of(" \n") + 1);
        return {std::nullopt, msg};
    }
    if (ctx.state != State::Done) {
        return {std::nullopt, "top level must be an object"};
    }

    TagTable table;
    table.entries_ = std::move(ctx.entries);
    return {std::move(table), "OK"};
}

std::pair<std::optional<TagTable>, std::string> TagTable::load_file(const std::string& path) {
    std::ifstream file(path);
    if (!file) {
        return {std::nullopt, "cannot open \"" + path + "\""};
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    return parse(buffer.str());
}

std::optional<double> TagTable::size_for(std::string_view family, int id) const {
    if (auto it = entries_.find({std::string(family), id}); it != entries_.end()) {
        return it->second.size;
    }
    if (auto it = entries_.find({std::string(), id}); it != entries_.end()) {
        return it->second.size;
    }
    return std::nullopt;
}
