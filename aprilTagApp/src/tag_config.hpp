/// @file tag_config.hpp
/// @brief Tag Config File parsing and per-tag Tag Size lookup. No EPICS record or asyn dependency.
///
/// File format:
///   {"tags": [{"id": 5, "size": 0.05, "family": "tag36h11", "name": "gripper"}, {"id": 0, "size": 0.162}]}

#pragma once
#include <array>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

/// Tag families supported by the plugin. Order matches the TagFamily mbbo.
inline constexpr std::array<std::string_view, 8> TAG_FAMILIES = {
    "tag36h11",       "tag25h9",          "tag16h5",          "tagCircle21h7",
    "tagCircle49h12", "tagStandard41h12", "tagStandard52h13", "tagCustom48h12",
};

/// One entry of the Tag Config File.
struct TagEntry {
    int id = -1;
    double size = 0.0;  ///< meters, edge of the black border square
    std::string family; ///< empty = matches any family
    std::string name;
};

/// Immutable table of TagEntry, keyed by (family, id).
class TagTable {
  public:
    /// Parse JSON text. Returns the table, or nullopt and an error message.
    static std::pair<std::optional<TagTable>, std::string> parse(std::string_view json);

    /// Read and parse a file. Returns the table, or nullopt and an error message.
    static std::pair<std::optional<TagTable>, std::string> load_file(const std::string& path);

    /// Tag Size for (family, id). A family-specific entry is used before a generic one.
    std::optional<double> size_for(std::string_view family, int id) const;

    size_t size() const { return entries_.size(); }

  private:
    std::map<std::pair<std::string, int>, TagEntry> entries_;
};
