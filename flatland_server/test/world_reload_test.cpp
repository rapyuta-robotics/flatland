#include <flatland_server/exceptions.h>
#include <flatland_server/timekeeper.h>
#include <flatland_server/world.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <boost/filesystem.hpp>
#include <fstream>
#include <iterator>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>

namespace fs = boost::filesystem;
using namespace flatland_server;

// World::LoadWorldEntities() runs again on every map update in Sootballs. A
// reload must delete what it replaces: before this test, every reload left
// the old layer and model bodies in Box2D and the old model plugins loaded.
class WorldReloadTest : public ::testing::Test
{
protected:
  static constexpr int kReloads = 10;

  void SetUp() override
  {
    data_dir = fs::path(__FILE__).parent_path() / "plugin_manager_tests/load_dummy_test";
    tmp_dir = fs::temp_directory_path() / fs::unique_path("flatland_reload_%%%%%%%%");
    fs::create_directories(tmp_dir);
    plugins_yaml = tmp_dir / "world_plugins.yaml";
    world_yaml = tmp_dir / "map.world.yaml";
    std::ofstream(plugins_yaml.string()) << "properties: {}\n";
    // one map layer and one model with a DummyModelPlugin
    std::ofstream(world_yaml.string())
      << "layers:\n  - name: \"2d\"\n    map: \"" << (data_dir / "map.yaml").string() << "\"\n"
      << "models:\n  - name: turtlebot1\n    model: \"turtlebot.model.yaml\"\n";
    node = rclcpp::Node::make_shared("test_world_reload");
  }

  void TearDown() override { fs::remove_all(tmp_dir); }

  World * MakeWorld()
  {
    return World::MakeWorld(node, world_yaml.string(), data_dir.string(), plugins_yaml.string());
  }

  static int FixtureCount(b2World * physics_world)
  {
    int n = 0;
    for (b2Body * b = physics_world->GetBodyList(); b; b = b->GetNext()) {
      for (b2Fixture * f = b->GetFixtureList(); f; f = f->GetNext()) n++;
    }
    return n;
  }

  fs::path data_dir, tmp_dir, plugins_yaml, world_yaml;
  rclcpp::Node::SharedPtr node;
};

TEST_F(WorldReloadTest, reload_keeps_bodies_fixtures_and_plugins_constant)
{
  std::unique_ptr<World> w(MakeWorld());
  Timekeeper timekeeper(node);
  timekeeper.SetMaxStepSize(0.01);

  w->LoadWorldEntities();
  // a model spawned at runtime is not in the world file and stays
  w->LoadModel((data_dir / "person.model.yaml").string(), "ns", "spawned1", Pose(2, 2, 0));
  Model * spawned = w->models_.back();
  for (int s = 0; s < 5; s++) w->Update(timekeeper);

  const int bodies = w->physics_world_->GetBodyCount();
  const int fixtures = FixtureCount(w->physics_world_);
  const size_t plugins = w->plugin_manager_.model_plugins_.size();

  for (int i = 2; i <= kReloads; i++) {
    w->LoadWorldEntities();
    for (int s = 0; s < 5; s++) w->Update(timekeeper);
    ASSERT_EQ(w->physics_world_->GetBodyCount(), bodies) << "reload " << i;
    ASSERT_EQ(FixtureCount(w->physics_world_), fixtures) << "reload " << i;
    ASSERT_EQ(w->plugin_manager_.model_plugins_.size(), plugins) << "reload " << i;
  }

  ASSERT_EQ(w->models_.size(), 2UL);
  EXPECT_NE(std::find(w->models_.begin(), w->models_.end(), spawned), w->models_.end());
  // every plugin belongs to a model of the world
  for (const auto & p : w->plugin_manager_.model_plugins_) {
    EXPECT_NE(std::find(w->models_.begin(), w->models_.end(), p->GetModel()), w->models_.end());
  }
}

TEST_F(WorldReloadTest, reload_releases_node_references)
{
  // the first world also makes the DebugVisualization singleton, which keeps
  // the node; compare against a world that was loaded once
  std::unique_ptr<World> w(MakeWorld());
  w->LoadWorldEntities();
  w.reset();
  const long once = node.use_count();

  w.reset(MakeWorld());
  for (int i = 1; i <= kReloads; i++) w->LoadWorldEntities();
  const long loaded = node.use_count();
  w.reset();

  EXPECT_LT(node.use_count(), loaded);
  EXPECT_EQ(node.use_count(), once);
}

// The simulation manager retries a world file that fails to load
TEST_F(WorldReloadTest, failed_loads_leave_nothing_behind)
{
  std::unique_ptr<World> once(MakeWorld());
  once->LoadWorldEntities();
  const int bodies = once->physics_world_->GetBodyCount();
  const int fixtures = FixtureCount(once->physics_world_);
  const size_t plugins = once->plugin_manager_.model_plugins_.size();
  const std::string good_world = [this]() {
    std::ifstream in(world_yaml.string());
    return std::string(std::istreambuf_iterator<char>(in), {});
  }();
  once.reset();

  std::unique_ptr<World> w(MakeWorld());
  std::ofstream(world_yaml.string())
    << good_world << "  - name: missing\n    model: \"does_not_exist.yaml\"\n";
  for (int i = 0; i < 3; i++) {
    EXPECT_THROW(w->LoadWorldEntities(), YAMLException);
  }
  std::ofstream(world_yaml.string()) << good_world;
  w->LoadWorldEntities();

  EXPECT_EQ(w->physics_world_->GetBodyCount(), bodies);
  EXPECT_EQ(FixtureCount(w->physics_world_), fixtures);
  EXPECT_EQ(w->plugin_manager_.model_plugins_.size(), plugins);
  EXPECT_EQ(w->models_.size(), 1UL);
}

TEST_F(WorldReloadTest, reload_from_inside_update_is_refused)
{
  std::unique_ptr<World> w(MakeWorld());
  w->LoadWorldEntities();
  w->in_update_ = true;
  EXPECT_THROW(w->LoadWorldEntities(), Exception);
  w->in_update_ = false;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
