#include <cstdio>
#include <fstream>
#include <string>

#include <epicsUnitTest.h>
#include <testMain.h>

#include "scope_exit.hpp"
#include "tag_config.hpp"

namespace {

void expect_error(const char* json, const std::string& expected_substr) {
    auto [table, msg] = TagTable::parse(json);
    testOk(!table.has_value() && msg.find(expected_substr) != std::string::npos, "%s -> \"%s\"", json,
           msg.c_str());
}

void test_valid() {
    auto [table, msg] = TagTable::parse(R"({"tags": [
        {"id": 5, "size": 0.05, "family": "tag36h11", "name": "gripper"},
        {"id": 5, "size": 0.08},
        {"id": 0, "size": 1}
    ]})");
    testOk(table.has_value(), "valid file parses: %s", msg.c_str());
    if (!table) {
        testSkip(6, "parse failed");
        return;
    }
    testOk1(table->size() == 3);
    testOk1(table->size_for("tag36h11", 5) == 0.05);
    testOk1(table->size_for("tag25h9", 5) == 0.08);
    testOk1(table->size_for("tag16h5", 0) == 1.0);
    testOk1(!table->size_for("tag36h11", 1).has_value());
    testOk1(!table->size_for("tag36h11", -1).has_value());
}

void test_empty_and_json5() {
    auto [empty, msg1] = TagTable::parse(R"({"tags": []})");
    testOk(empty.has_value() && empty->size() == 0, "empty tags list is valid");

    auto [json5, msg2] = TagTable::parse("{tags: [{id: 1, size: 0.1,}], // comment\n}");
    testOk(json5.has_value() && json5->size() == 1, "JSON5 (EPICS yajl default) accepted: %s", msg2.c_str());
}

void test_invalid() {
    expect_error("", "");
    expect_error("{\"tags\": [", "");
    expect_error("[]", "unexpected array");
    expect_error("{}", "missing key \"tags\"");
    expect_error(R"({"tags": {}})", "unexpected object");
    expect_error(R"({"tags": [], "other": 1})", "unknown key \"other\"");
    expect_error(R"({"tags": [], "tags": []})", "duplicate key \"tags\"");
    expect_error(R"({"tags": [{"size": 0.1}]})", "tags[0]: missing \"id\"");
    expect_error(R"({"tags": [{"id": 1}]})", "tags[0]: missing \"size\"");
    expect_error(R"({"tags": [{"id": -1, "size": 0.1}]})", "\"id\" must be an integer >= 0");
    expect_error(R"({"tags": [{"id": 1.5, "size": 0.1}]})", "wrong type for \"id\"");
    expect_error(R"({"tags": [{"id": "1", "size": 0.1}]})", "wrong type for \"id\"");
    expect_error(R"({"tags": [{"id": 1, "size": 0}]})", "\"size\" must be > 0");
    expect_error(R"({"tags": [{"id": 1, "size": -0.1}]})", "\"size\" must be > 0");
    expect_error(R"({"tags": [{"id": 1, "size": 0.1, "family": "tag99h9"}]})", "unknown family");
    expect_error(R"({"tags": [{"id": 1, "size": 0.1, "family": 3}]})", "wrong type for \"family\"");
    expect_error(R"({"tags": [{"id": 1, "size": 0.1, "color": "red"}]})", "unknown key \"color\"");
    expect_error(R"({"tags": [{"id": 1, "id": 2, "size": 0.1}]})", "duplicate key \"id\"");
    expect_error(R"({"tags": [{"id": 1, "size": 0.1}, {"id": 1, "size": 0.2}]})",
                 "tags[1]: duplicate (family, id)");
    expect_error(R"({"tags": [{"id": 1, "size": 0.1, "family": "tag16h5"},
                              {"id": 1, "size": 0.2, "family": "tag16h5"}]})",
                 "duplicate (family, id)");
}

void test_load_file() {
    auto [missing, msg1] = TagTable::load_file("/nonexistent/tags.json");
    testOk(!missing.has_value() && msg1.find("cannot open") != std::string::npos, "missing file: %s",
           msg1.c_str());

    std::string path = "test_tag_config_tmp.json";
    auto cleanup = scope_exit([&path] { std::remove(path.c_str()); });
    std::ofstream(path) << R"({"tags": [{"id": 3, "size": 0.2}]})";
    auto [table, msg2] = TagTable::load_file(path);
    testOk(table.has_value() && table->size_for("tag36h11", 3) == 0.2, "load from file: %s", msg2.c_str());
}

void test_scope_exit() {
    int count = 0;
    {
        auto guard = scope_exit([&count] { count++; });
        testOk1(count == 0);
    }
    testOk1(count == 1);
}

} // namespace

MAIN(testTagConfig) {
    testPlan(33);
    test_valid();
    test_empty_and_json5();
    test_invalid();
    test_load_file();
    test_scope_exit();
    return testDone();
}
