/**
 * @file test_klipper_master_literal.cpp
 * @brief Tests for the Python ast.literal_eval subset parser (KLIPPY-011).
 */

#include <gtest/gtest.h>

#include "tether/klipper/host/PythonLiteral.hpp"

#include <string>

namespace tether::klipper::host {
namespace {

using StatusList = tether::klipper::host::StatusList;
using StatusMap = tether::klipper::host::StatusMap;

const StatusList* listOf(const StatusValue& v)
{
    if (const auto* p =
            std::get_if<std::unique_ptr<StatusList>>(&v.data))
        return p->get();
    return nullptr;
}
const StatusMap* mapOf(const StatusValue& v)
{
    if (const auto* p = std::get_if<std::unique_ptr<StatusMap>>(&v.data))
        return p->get();
    return nullptr;
}

TEST(PythonLiteral, Scalars) {
    EXPECT_EQ(std::get<int64_t>(parsePythonLiteral("42").data), 42);
    EXPECT_EQ(std::get<int64_t>(parsePythonLiteral("-17").data), -17);
    EXPECT_EQ(std::get<int64_t>(parsePythonLiteral("+5").data), 5);
    EXPECT_DOUBLE_EQ(std::get<double>(parsePythonLiteral("2.5").data), 2.5);
    EXPECT_DOUBLE_EQ(std::get<double>(parsePythonLiteral(".5").data), 0.5);
    EXPECT_DOUBLE_EQ(std::get<double>(parsePythonLiteral("1e3").data), 1000.0);
    EXPECT_EQ(std::get<int64_t>(parsePythonLiteral("1_000").data), 1000);
    EXPECT_TRUE(std::get<bool>(parsePythonLiteral("True").data));
    EXPECT_FALSE(std::get<bool>(parsePythonLiteral("False").data));
    EXPECT_TRUE(std::holds_alternative<std::monostate>(
        parsePythonLiteral("None").data));
}

TEST(PythonLiteral, Strings) {
    EXPECT_EQ(std::get<std::string>(parsePythonLiteral("'abc'").data), "abc");
    EXPECT_EQ(std::get<std::string>(parsePythonLiteral("\"a\\nb\"").data),
              "a\nb");
    EXPECT_EQ(std::get<std::string>(parsePythonLiteral("'a\\'b'").data),
              "a'b");
    EXPECT_EQ(std::get<std::string>(parsePythonLiteral("r'a\\nb'").data),
              "a\\nb");
    EXPECT_EQ(std::get<std::string>(parsePythonLiteral("'\\x41\\u0042'")
                                        .data),
              "AB");
    EXPECT_EQ(std::get<std::string>(
                  parsePythonLiteral("'''triple\nline'''").data),
              "triple\nline");
    EXPECT_EQ(std::get<std::string>(parsePythonLiteral("u'uni'").data),
              "uni");
}

TEST(PythonLiteral, ListsTuplesDicts) {
    auto v = parsePythonLiteral("[1, 'a', True, None, [2]]");
    const StatusList* l = listOf(v);
    ASSERT_NE(l, nullptr);
    ASSERT_EQ(l->items.size(), 5u);
    EXPECT_EQ(std::get<int64_t>(l->items[0].data), 1);
    EXPECT_EQ(std::get<std::string>(l->items[1].data), "a");

    // Tuple becomes a list (JSON array).
    v = parsePythonLiteral("(1, 2)");
    l = listOf(v);
    ASSERT_NE(l, nullptr);
    EXPECT_EQ(l->items.size(), 2u);

    // (x) is parenthesized x, not a tuple.
    v = parsePythonLiteral("(5)");
    EXPECT_EQ(std::get<int64_t>(v.data), 5);

    // Dict.
    v = parsePythonLiteral("{'a': 1, 'b': [True]}");
    const StatusMap* m = mapOf(v);
    ASSERT_NE(m, nullptr);
    EXPECT_TRUE(m->items.count("a"));
    EXPECT_EQ(std::get<int64_t>(m->items.at("a").data), 1);
    EXPECT_TRUE(m->items.count("b"));

    // Empty containers.
    EXPECT_NE(listOf(parsePythonLiteral("[]")), nullptr);
    EXPECT_NE(mapOf(parsePythonLiteral("{}")), nullptr);
    EXPECT_NE(listOf(parsePythonLiteral("()")), nullptr);
}

TEST(PythonLiteral, DictKeyCoercion) {
    auto v = parsePythonLiteral("{1: 'a', True: 'b', None: 'c', 2.5: 'd'}");
    const StatusMap* m = mapOf(v);
    ASSERT_NE(m, nullptr);
    // json.dumps key coercion.
    EXPECT_TRUE(m->items.count("1"));
    EXPECT_TRUE(m->items.count("true"));
    EXPECT_TRUE(m->items.count("null"));
    EXPECT_TRUE(m->items.count("2.5"));
}

TEST(PythonLiteral, RejectsNonLiterals) {
    EXPECT_THROW(parsePythonLiteral("1+2j"), LiteralError);
    EXPECT_THROW(parsePythonLiteral("{1,2}"), LiteralError);
    EXPECT_THROW(parsePythonLiteral("b'bytes'"), LiteralError);
    EXPECT_THROW(parsePythonLiteral("f'{x}'"), LiteralError);
    EXPECT_THROW(parsePythonLiteral("unknown_name"), LiteralError);
    EXPECT_THROW(parsePythonLiteral("[1,2"), LiteralError);
    EXPECT_THROW(parsePythonLiteral("{'a'}"), LiteralError); // set of str
    EXPECT_THROW(parsePythonLiteral("1 2"), LiteralError);
    EXPECT_THROW(parsePythonLiteral(""), LiteralError);
    EXPECT_THROW(parsePythonLiteral("{(1,2): 3}"), LiteralError); // tuple key
}

TEST(PythonLiteral, WhitespaceAndSignEdgeCases) {
    auto v = parsePythonLiteral("  [ 1 , 2 ] ");
    ASSERT_NE(listOf(v), nullptr);
    EXPECT_EQ(listOf(v)->items.size(), 2u);
    EXPECT_EQ(std::get<int64_t>(parsePythonLiteral("- 42").data), -42);
    // Numeric +/- folding (complex-construction grammar).
    EXPECT_EQ(std::get<int64_t>(parsePythonLiteral("1+2").data), 3);
    EXPECT_EQ(std::get<int64_t>(parsePythonLiteral("5-8").data), -3);
}

TEST(PythonLiteral, JsonRoundTrip) {
    auto v = parsePythonLiteral("{'k': [1, 2.5, 'x', True, None]}");
    EXPECT_EQ(statusValueToJson(v),
              "{\"k\":[1,2.5,\"x\",true,null]}");
    EXPECT_EQ(statusValueToJson(parsePythonLiteral("'a\"b'")), "\"a\\\"b\"");
}

} // namespace
} // namespace tether::klipper::host
