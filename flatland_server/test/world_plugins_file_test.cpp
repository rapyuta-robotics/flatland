#include <flatland_msgs/srv/spawn_model.hpp>
#include <flatland_server/exceptions.h>
#include <flatland_server/simulation_manager.h>
#include <flatland_server/world.h>
#include <gtest/gtest.h>
#include <rosgraph_msgs/msg/clock.hpp>

#include <boost/filesystem.hpp>
#include <chrono>
#include <fstream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>

namespace fs = boost::filesystem;
using namespace flatland_server;
using namespace std::chrono_literals;

// Worlds whose properties and world plugins are in a file of their own, and
// whose world file (layers and models) is loaded later.
class WorldPluginsFileTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    data_dir = fs::path(__FILE__).parent_path() / "load_world_tests/simple_test_A";
    tmp_dir = fs::temp_directory_path() / fs::unique_path("flatland_world_%%%%%%%%");
    fs::create_directories(tmp_dir);
    world_yaml = tmp_dir / "map.world.yaml";
    plugins_yaml = tmp_dir / "world_plugins.yaml";
    WriteFile(plugins_yaml, "properties: {velocity_iterations: 3, position_iterations: 4}\n");
  }

  void TearDown() override
  {
    if (sim_thread.joinable()) {
      sim_man->Shutdown();
      sim_thread.join();
    }
    sim_man.reset();
    w.reset();
    fs::remove_all(tmp_dir);
  }

  static void WriteFile(const fs::path & file, const std::string & content)
  {
    // write then rename, so a reader never sees a partial file
    fs::path partial = file.string() + ".partial";
    std::ofstream(partial.string()) << content;
    fs::rename(partial, file);
  }

  void WriteWorldFile()
  {
    WriteFile(
      world_yaml, "layers:\n"
                  "  - name: \"2d\"\n"
                  "    map: \"" +
                    (data_dir / "map.yaml").string() +
                    "\"\n"
                    "  - name: [\"3d\", \"4d\", \"5d\"]\n"
                    "models:\n"
                    "  - name: turtlebot1\n"
                    "    model: \"turtlebot.model.yaml\"\n"
                    "  - name: chair1\n"
                    "    pose: [1.2, 3.5, 2.123]\n"
                    "    model: \"chair.model.yaml\"\n");
  }

  World * MakeWorld(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  {
    node = rclcpp::Node::make_shared("test_world_plugins_file", options);
    w.reset(
      World::MakeWorld(node, world_yaml.string(), data_dir.string(), plugins_yaml.string()));
    return w.get();
  }

  fs::path data_dir, tmp_dir, world_yaml, plugins_yaml;
  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<World> w;
  std::unique_ptr<SimulationManager> sim_man;
  std::thread sim_thread;
};

TEST_F(WorldPluginsFileTest, make_world_reads_properties_and_defers_entities)
{
  WriteWorldFile();
  MakeWorld();

  EXPECT_EQ(w->physics_velocity_iterations_, 3);
  EXPECT_EQ(w->physics_position_iterations_, 4);
  EXPECT_TRUE(w->layers_.empty());
  EXPECT_TRUE(w->models_.empty());

  w->LoadWorldEntities();

  EXPECT_EQ(w->layers_.size(), 2UL);
  ASSERT_EQ(w->models_.size(), 2UL);
  // relative model paths resolve against models_path, not the world file
  EXPECT_EQ(w->models_[0]->GetName(), "turtlebot1");
  EXPECT_EQ(w->models_[1]->GetName(), "chair1");
  EXPECT_NEAR(w->models_[1]->bodies_[0]->physics_body_->GetPosition().x, 1.2, 1e-5);
}

TEST_F(WorldPluginsFileTest, load_entities_throws_while_world_file_is_missing)
{
  MakeWorld();

  try {
    w->LoadWorldEntities();
    FAIL() << "expected YAMLException";
  } catch (const YAMLException & e) {
    EXPECT_NE(std::string(e.what()).find("File does not exist"), std::string::npos) << e.what();
  }
  EXPECT_TRUE(w->layers_.empty());

  // the same world loads once the file is there
  WriteWorldFile();
  w->LoadWorldEntities();
  EXPECT_EQ(w->layers_.size(), 2UL);
}

TEST_F(WorldPluginsFileTest, load_entities_again_replaces_layers_and_models)
{
  WriteWorldFile();
  MakeWorld();
  w->LoadWorldEntities();
  w->LoadWorldEntities();

  EXPECT_EQ(w->layers_.size(), 2UL);
  EXPECT_EQ(w->layers_name_map_.size(), 2UL);
  EXPECT_EQ(w->cfr_.LayersCount(), 4);
  EXPECT_EQ(w->models_.size(), 2UL);
}

TEST_F(WorldPluginsFileTest, duplicate_model_in_world_file_is_an_error)
{
  WriteFile(
    world_yaml, "layers:\n  - name: [\"4d\", \"5d\"]\nmodels:\n"
                "  - {name: chair1, model: chair.model.yaml}\n"
                "  - {name: chair1, model: chair.model.yaml}\n");
  MakeWorld();

  try {
    w->LoadWorldEntities();
    FAIL() << "expected YAMLException";
  } catch (const YAMLException & e) {
    EXPECT_NE(std::string(e.what()).find("\"chair1\" already exists"), std::string::npos)
      << e.what();
  }
}

TEST_F(WorldPluginsFileTest, node_parameters_override_solver_iterations)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"velocity_iterations", 1}, {"position_iterations", 2}});
  options.automatically_declare_parameters_from_overrides(true);
  MakeWorld(options);

  EXPECT_EQ(w->physics_velocity_iterations_, 1);
  EXPECT_EQ(w->physics_position_iterations_, 2);
}

// flatland_server_node declares the parameters with 0, which means "use the file"
TEST_F(WorldPluginsFileTest, zero_solver_iterations_parameters_keep_file_values)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"velocity_iterations", 0}, {"position_iterations", 0}});
  options.automatically_declare_parameters_from_overrides(true);
  MakeWorld(options);

  EXPECT_EQ(w->physics_velocity_iterations_, 3);
  EXPECT_EQ(w->physics_position_iterations_, 4);
}

TEST_F(WorldPluginsFileTest, world_plugins_come_from_plugins_file)
{
  WriteFile(
    plugins_yaml, "properties: {}\nplugins:\n  - {type: NoSuchWorldPlugin, name: missing}\n");

  EXPECT_THROW(MakeWorld(), PluginException);
}

TEST_F(WorldPluginsFileTest, missing_properties_in_plugins_file_is_an_error)
{
  WriteFile(plugins_yaml, "plugins: []\n");

  EXPECT_THROW(MakeWorld(), YAMLException);
}

// The simulation waits for the world file: the clock runs, but the services
// are not offered until the layers and models are loaded.
TEST_F(WorldPluginsFileTest, simulation_waits_for_world_file)
{
  node = rclcpp::Node::make_shared("test_world_plugins_file");
  auto client_node = rclcpp::Node::make_shared("test_world_plugins_file_client");
  auto client = client_node->create_client<flatland_msgs::srv::SpawnModel>("spawn_model");
  int clock_count = 0;
  auto clock_sub = client_node->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", 10, [&clock_count](const rosgraph_msgs::msg::Clock &) { clock_count++; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(client_node);

  sim_man = std::make_unique<SimulationManager>(
    node, world_yaml.string(), data_dir.string(), plugins_yaml.string(), 1000, 1 / 1000.0, false,
    0);
  sim_thread = std::thread([this]() { sim_man->Main(); });

  auto deadline = std::chrono::steady_clock::now() + 10s;
  while (clock_count < 20 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_once(10ms);
  }
  ASSERT_GE(clock_count, 20) << "clock does not run while waiting";
  EXPECT_FALSE(client->service_is_ready());

  WriteWorldFile();

  ASSERT_TRUE(client->wait_for_service(10s));
  EXPECT_EQ(sim_man->world_->layers_.size(), 2UL);
  EXPECT_EQ(sim_man->world_->models_.size(), 2UL);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
