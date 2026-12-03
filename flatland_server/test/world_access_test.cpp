#include <flatland_server/model_plugin.h>
#include <flatland_server/world.h>
#include <flatland_server/world_plugin.h>
#include <gtest/gtest.h>

#include <boost/filesystem.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace fs = boost::filesystem;
using namespace flatland_server;

class TestModelPlugin : public ModelPlugin
{
public:
  void OnInitialize(const YAML::Node &) override {}
};

class TestWorldPlugin : public WorldPlugin
{
public:
  void OnInitialize(const YAML::Node &, YamlReader &) override {}
};

class WorldAccessTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = rclcpp::Node::make_shared("test_world_access");
    fs::path world_yaml =
      fs::path(__FILE__).parent_path() / "load_world_tests/simple_test_A/world.yaml";
    w.reset(World::MakeWorld(node, world_yaml.string()));
  }

  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<World> w;
};

TEST_F(WorldAccessTest, model_returns_owning_world_and_its_message_server)
{
  ASSERT_FALSE(w->models_.empty());
  for (const Model * m : w->models_) {
    EXPECT_EQ(&m->GetWorld(), w.get());
    EXPECT_EQ(&m->GetMessageServer(), &w->message_server);
  }
}

TEST_F(WorldAccessTest, model_and_world_share_message_topics)
{
  int received = 0;
  auto sub = w->message_server.subscribe<int>("t", [&received](const int & v) { received = v; });

  w->models_[0]->GetMessageServer().advertise<int>("t").publish(7);

  EXPECT_EQ(received, 7);
}

TEST_F(WorldAccessTest, world_plugin_returns_world)
{
  TestWorldPlugin plugin;
  YAML::Node config;
  YamlReader world_config(node);
  plugin.Initialize(node, w.get(), "name", "type", config, world_config);

  const WorldPlugin & const_plugin = plugin;
  EXPECT_EQ(const_plugin.GetWorld(), w.get());
}

TEST_F(WorldAccessTest, model_plugin_get_model_is_const)
{
  TestModelPlugin plugin;
  plugin.Initialize(node, "type", "name", w->models_[0], YAML::Node());

  const ModelPlugin & const_plugin = plugin;
  EXPECT_EQ(const_plugin.GetModel(), w->models_[0]);
  EXPECT_EQ(&const_plugin.GetModel()->GetWorld(), w.get());
}

// The parent transform is the body pose from the model file, not the world pose
TEST_F(WorldAccessTest, body_parent_transform_is_pose_in_model)
{
  Model * turtlebot2 = w->models_[1];  // spawned at [3, 4.5, 3.14159]
  ASSERT_EQ(turtlebot2->GetName(), "turtlebot2");

  const Pose & base = turtlebot2->GetBody("base")->GetParentTransform();
  EXPECT_DOUBLE_EQ(base.x, 0.0);
  EXPECT_DOUBLE_EQ(base.y, 0.0);
  EXPECT_DOUBLE_EQ(base.theta, 0.0);

  const Pose & left_wheel = turtlebot2->GetBody("left_wheel")->GetParentTransform();
  EXPECT_DOUBLE_EQ(left_wheel.x, -1.0);
  EXPECT_DOUBLE_EQ(left_wheel.y, 0.0);

  const Pose & tail = turtlebot2->GetBody("tail")->GetParentTransform();
  EXPECT_DOUBLE_EQ(tail.theta, 0.52);

  // the physics body is at the world pose
  EXPECT_NEAR(turtlebot2->GetBody("base")->physics_body_->GetPosition().x, 3.0, 1e-5);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
