#include <flatland_server/message_server.h>
#include <gtest/gtest.h>

#include <stdexcept>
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
  auto sub1 =
    server.subscribe<TestMessage>("a", [&first](const TestMessage & m) { first.push_back(m.id); });
  auto pub = server.advertise<TestMessage>("a");
  auto sub2 = server.subscribe<TestMessage>(
    "a", [&second](const TestMessage & m) { second.push_back(m.id); });

  pub.publish({1, "x"});
  pub.publish({2, "y"});

  EXPECT_EQ(first, (std::vector<int>{1, 2}));
  EXPECT_EQ(second, (std::vector<int>{1, 2}));
}

TEST(MessageServerTest, topics_are_separate)
{
  MessageServer server;
  int a_count = 0, b_count = 0;
  auto sub_a = server.subscribe<TestMessage>("a", [&a_count](const TestMessage &) { a_count++; });
  auto sub_b = server.subscribe<int>("b", [&b_count](const int & v) { b_count += v; });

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
  auto sub = server.subscribe<int>("t", [&sum](const int & v) { sum += v; });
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
  auto sub_reply = server.subscribe<int>("reply", [&reply](const int & v) { reply = v; });
  auto sub_request =
    server.subscribe<int>("request", [&reply_pub](const int & v) { reply_pub.publish(v * 2); });

  server.advertise<int>("request").publish(21);

  EXPECT_EQ(reply, 42);
}

// The subscription ends with its handle, so a plugin that is deleted (with
// its Subscriber members) is not called again.
TEST(MessageServerTest, destroyed_subscriber_is_not_called)
{
  MessageServer server;
  auto pub = server.advertise<int>("t");
  int kept = 0, dropped = 0;
  auto keep = server.subscribe<int>("t", [&kept](const int &) { kept++; });
  {
    auto drop = server.subscribe<int>("t", [&dropped](const int &) { dropped++; });
    pub.publish(1);
  }
  pub.publish(2);

  EXPECT_EQ(kept, 2);
  EXPECT_EQ(dropped, 1);
}

TEST(MessageServerTest, copies_of_a_subscriber_share_the_subscription)
{
  MessageServer server;
  auto pub = server.advertise<int>("t");
  int count = 0;
  flatland_server::Subscriber<int> member;
  {
    auto sub = server.subscribe<int>("t", [&count](const int &) { count++; });
    member = sub;
  }
  pub.publish(1);
  member = flatland_server::Subscriber<int>();
  pub.publish(2);

  EXPECT_EQ(count, 1);
}

// A callback may subscribe on the topic it is called for; the new subscriber
// gets the next message, not the current one.
TEST(MessageServerTest, callback_can_subscribe_to_same_topic)
{
  MessageServer server;
  auto pub = server.advertise<int>("t");
  std::vector<flatland_server::Subscriber<int>> added;
  int added_calls = 0;
  auto sub = server.subscribe<int>("t", [&](const int &) {
    for (int i = 0; i < 100; i++) {
      added.push_back(server.subscribe<int>("t", [&added_calls](const int &) { added_calls++; }));
    }
  });

  pub.publish(1);
  EXPECT_EQ(added_calls, 0);
  added.resize(1);
  sub = flatland_server::Subscriber<int>();
  pub.publish(2);
  EXPECT_EQ(added_calls, 1);
}

// subscribe() compacts the list while publish() runs: publish() must use a copy
TEST(MessageServerTest, callback_drops_and_adds_subscribers)
{
  MessageServer server;
  auto pub = server.advertise<int>("t");
  int b_calls = 0, c_calls = 0, d_calls = 0;
  flatland_server::Subscriber<int> d;
  auto b = server.subscribe<int>("t", [&b_calls](const int &) { b_calls++; });
  auto a = server.subscribe<int>("t", [&](const int &) {
    b = flatland_server::Subscriber<int>();
    d = server.subscribe<int>("t", [&d_calls](const int &) { d_calls++; });
  });
  auto c = server.subscribe<int>("t", [&c_calls](const int &) { c_calls++; });

  pub.publish(1);

  EXPECT_EQ(b_calls, 1);
  EXPECT_EQ(c_calls, 1);
  EXPECT_EQ(d_calls, 0);
}

TEST(MessageServerTest, publisher_outlives_server)
{
  flatland_server::Publisher<int> pub;
  {
    MessageServer server;
    pub = server.advertise<int>("t");
  }
  EXPECT_NO_THROW(pub.publish(1));
}

TEST(MessageServerTest, topic_with_other_type_is_an_error)
{
  MessageServer server;
  auto pub = server.advertise<int>("t");
  EXPECT_THROW(server.advertise<TestMessage>("t"), std::invalid_argument);
  EXPECT_THROW(
    auto sub = server.subscribe<double>("t", [](const double &) {}), std::invalid_argument);
}

TEST(MessageServerTest, default_publisher_throws_on_publish)
{
  flatland_server::Publisher<int> pub;
  EXPECT_THROW(pub.publish(1), std::logic_error);
}
