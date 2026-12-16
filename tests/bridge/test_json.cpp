#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "rcs/bridge/json.hpp"

namespace {

using namespace rcs::bridge;

TEST(Json, ParsesEveryKindOfValue) {
  const auto v = json::parse(
      R"( {"a": [1, -2.5, 3e2, 0, -0.0, 1E-2], "b": {"c": null, "d": true, "e": false},
           "s": "x\"\\\/\b\f\n\r\t\u00e9\ud83d\ude00"} )");
  ASSERT_TRUE(v);
  ASSERT_TRUE(v->is_object());
  const auto* a = v->find("a");
  ASSERT_NE(a, nullptr);
  ASSERT_EQ(a->items.size(), 6U);
  EXPECT_EQ(a->items[0].number, 1.0);
  EXPECT_EQ(a->items[1].number, -2.5);
  EXPECT_EQ(a->items[2].number, 300.0);
  EXPECT_EQ(a->items[5].number, 0.01);
  const auto* b = v->find("b");
  ASSERT_NE(b, nullptr);
  EXPECT_TRUE(b->find("c")->is_null());
  EXPECT_TRUE(b->find("d")->boolean);
  EXPECT_EQ(b->find("e")->type, json::Value::Type::kBool);
  EXPECT_EQ(v->find("s")->string, "x\"\\/\b\f\n\r\t\xc3\xa9\xf0\x9f\x98\x80");
  EXPECT_EQ(v->find("missing"), nullptr);
}

TEST(Json, RefusesWhatRfc8259Forbids) {
  for (const char* bad : {"",
                          " ",
                          "{",
                          "[1,]",
                          "{\"a\":1,}",
                          "01",
                          "-",
                          "1.",
                          ".5",
                          "1e",
                          "+1",
                          "NaN",
                          "Infinity",
                          "tru",
                          "nul",
                          "'a'",
                          "\"a",
                          "\"\\x\"",
                          "\"\\u12\"",
                          "\"\\ud800\"",
                          "\"\\udc00\"",
                          "\"\\ud800\\u0041\"",
                          "\"a\tb\"",
                          "{\"a\":1,\"a\":2}",
                          "{1:2}",
                          "[1 2]",
                          "1 2",
                          "1e400",
                          "-1e400",
                          "/* c */ 1",
                          "\"\xc0\xaf\""}) {
    std::string why;
    EXPECT_FALSE(json::parse(bad, &why)) << bad;
    EXPECT_FALSE(why.empty()) << bad;
  }
}

TEST(Json, UnderflowIsZeroAndDepthIsLimited) {
  const auto tiny = json::parse("1e-400");
  ASSERT_TRUE(tiny);
  EXPECT_EQ(tiny->number, 0.0);
  std::string deep16 = std::string(16, '[') + std::string(16, ']');
  std::string deep17 = std::string(17, '[') + std::string(17, ']');
  EXPECT_TRUE(json::parse(deep16));
  EXPECT_FALSE(json::parse(deep17));
}

TEST(Json, WriterNumbersAndEscapes) {
  std::string out;
  json::Writer w(out);
  w.begin_object()
      .key("a")
      .number(1.5)
      .key("b")
      .number(2.0)
      .key("c")
      .number(-0.0000001)
      .key("d")
      .number(std::nan(""))
      .key("e")
      .number(std::numeric_limits<double>::infinity())
      .key("f")
      .number(0.1234567, 3)
      .key("g")
      .integer(-7)
      .key("h")
      .uinteger(18446744073709551615ULL)
      .key("q\"")
      .string("tab\tnl\nctl\x01");
  w.key("arr").begin_array().number(1).begin_array().end_array().null().boolean(false).end_array();
  w.end_object();
  EXPECT_EQ(out,
            R"({"a":1.5,"b":2,"c":0,"d":null,"e":null,"f":0.123,"g":-7,"h":18446744073709551615,)"
            R"("q\"":"tab\tnl\nctl\u0001","arr":[1,[],null,false]})");
  EXPECT_TRUE(json::parse(out));
}

TEST(Json, WriteReadsBackExactly) {
  const char* text = R"({"x":[0.1,1e-300,-12345.6789,123456789012345680000],"y":"\u0001é"})";
  const auto v = json::parse(text);
  ASSERT_TRUE(v);
  const std::string once = json::write(*v);
  const auto again = json::parse(once);
  ASSERT_TRUE(again);
  EXPECT_EQ(json::write(*again), once);
  EXPECT_EQ(again->find("x")->items[1].number, 1e-300);
  EXPECT_EQ(json::quote("a\"b"), R"("a\"b")");
}

}  // namespace
