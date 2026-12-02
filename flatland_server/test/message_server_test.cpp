#include <flatland_server/message_server.h>
#include <gtest/gtest.h>

#include <string>
#include <vector>

using flatland_server::MessageServer;

struct TestMessage
{
  int id;
  std::string text;
};

TEST(MessageServerTest, publish_reaches_all_subscribers_of_topic)
{
  MessageServer server;
  std::vector<int> first, second;
  server.subscribe<TestMessage>("a", [&first](const TestMessage & m) { first.push_back(m.id); });
  auto pub = server.advertise<TestMessage>("a");
  server.subscribe<TestMessage>("a", [&second](const TestMessage & m) { second.push_back(m.id); });

  pub.publish({1, "x"});
  pub.publish({2, "y"});

  EXPECT_EQ(first, (std::vector<int>{1, 2}));
  EXPECT_EQ(second, (std::vector<int>{1, 2}));
}

TEST(MessageServerTest, topics_are_separate)
{
  MessageServer server;
  int a_count = 0, b_count = 0;
  server.subscribe<TestMessage>("a", [&a_count](const TestMessage &) { a_count++; });
  server.subscribe<int>("b", [&b_count](const int & v) { b_count += v; });

  server.advertise<int>("b").publish(5);

  EXPECT_EQ(a_count, 0);
  EXPECT_EQ(b_count, 5);
}

TEST(MessageServerTest, publish_without_subscriber_is_noop)
{
  MessageServer server;
  auto pub = server.advertise<TestMessage>("nobody");
  EXPECT_NO_THROW(pub.publish({1, "x"}));
}

TEST(MessageServerTest, publishers_of_same_topic_share_subscribers)
{
  MessageServer server;
  auto pub_before = server.advertise<int>("t");
  int sum = 0;
  server.subscribe<int>("t", [&sum](const int & v) { sum += v; });
  auto pub_after = server.advertise<int>("t");

  pub_before.publish(1);
  pub_after.publish(10);

  EXPECT_EQ(sum, 11);
}

// A callback may publish on another topic (plugins answer requests this way).
TEST(MessageServerTest, callback_can_publish_on_other_topic)
{
  MessageServer server;
  auto reply_pub = server.advertise<int>("reply");
  int reply = 0;
  server.subscribe<int>("reply", [&reply](const int & v) { reply = v; });
  server.subscribe<int>("request", [&reply_pub](const int & v) { reply_pub.publish(v * 2); });

  server.advertise<int>("request").publish(21);

  EXPECT_EQ(reply, 42);
}
