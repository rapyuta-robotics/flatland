#include <flatland_msgs/srv/spawn_model.hpp>
#include <flatland_server/simulation_manager.h>
#include <gtest/gtest.h>

#include <atomic>
#include <boost/filesystem.hpp>
#include <chrono>
#include <fstream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <string>
#include <thread>

namespace fs = boost::filesystem;
using namespace flatland_server;
using namespace std::chrono_literals;

class SimulationManagerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    data_dir = fs::path(__FILE__).parent_path() / "load_world_tests/simple_test_A";
    tmp_dir = fs::temp_directory_path() / fs::unique_path("flatland_simman_%%%%%%%%");
    fs::create_directories(tmp_dir);
    plugins_yaml = tmp_dir / "world_plugins.yaml";
    world_yaml = tmp_dir / "map.world.yaml";
    std::ofstream(plugins_yaml.string()) << "properties: {}\n";
    node = rclcpp::Node::make_shared("test_simulation_manager");
    client_node = rclcpp::Node::make_shared("test_simulation_manager_client");
    executor.add_node(client_node);
  }

  void TearDown() override
  {
    if (sim_thread.joinable()) {
      sim_man->Shutdown();
      sim_thread.join();
    }
    fs::remove_all(tmp_dir);
  }

  // Runs Main() in a thread; main_error is set if Main() throws
  void StartCatching()
  {
    sim_thread = std::thread([this]() {
      try {
        main_result = sim_man->Main();
      } catch (const std::exception & e) {
        main_error = e.what();
      }
      main_returned = true;
    });
  }

  bool WaitForMainToReturn(std::chrono::seconds timeout)
  {
    auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!main_returned && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(10ms);
    }
    return main_returned;
  }

  void Start()
  {
    sim_thread = std::thread([this]() { sim_man->Main(); });
  }

  // First /clock stamp, in seconds
  double FirstClockStamp()
  {
    double stamp = -1;
    auto sub = client_node->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", 10, [&stamp](const rosgraph_msgs::msg::Clock & msg) {
        if (stamp < 0) stamp = rclcpp::Time(msg.clock).seconds();
      });
    Start();
    auto deadline = std::chrono::steady_clock::now() + 10s;
    while (stamp < 0 && std::chrono::steady_clock::now() < deadline) {
      executor.spin_once(10ms);
    }
    return stamp;
  }

  fs::path data_dir, tmp_dir, plugins_yaml, world_yaml;
  std::atomic<bool> main_returned{false};
  std::atomic<bool> main_result{true};
  std::string main_error;
  rclcpp::Node::SharedPtr node, client_node;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::unique_ptr<SimulationManager> sim_man;
  std::thread sim_thread;
};

TEST_F(SimulationManagerTest, clock_starts_at_zero_by_default)
{
  sim_man = std::make_unique<SimulationManager>(
    node, (data_dir / "world.yaml").string(), 1000, 1 / 1000.0, false, 0);

  double stamp = FirstClockStamp();
  ASSERT_GE(stamp, 0) << "no /clock message";
  EXPECT_LT(stamp, 100.0);
}

TEST_F(SimulationManagerTest, clock_starts_at_wall_time_when_set)
{
  sim_man = std::make_unique<SimulationManager>(
    node, (data_dir / "world.yaml").string(), 1000, 1 / 1000.0, false, 0);
  sim_man->start_clock_at_wall_time_ = true;

  rclcpp::Clock system_clock(RCL_SYSTEM_TIME);
  const double before = system_clock.now().seconds();
  double stamp = FirstClockStamp();
  ASSERT_GE(stamp, 0) << "no /clock message";
  // the simulation runs at real time here (1000 Hz, 1 ms steps)
  EXPECT_GE(stamp, before);
  EXPECT_LE(stamp, system_clock.now().seconds() + 1.0);
}

// Ctrl-C while the server waits for the world file: Main() must return
// without making the services on a context that is shut down.
TEST_F(SimulationManagerTest, shutdown_while_waiting_for_world_file_returns)
{
  // its own context, so that the other tests keep the default one
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto waiting_node =
    rclcpp::Node::make_shared("waiting_server", rclcpp::NodeOptions().context(context));
  auto watcher = rclcpp::Node::make_shared("watcher", rclcpp::NodeOptions().context(context));
  int clock_count = 0;
  auto sub = watcher->create_subscription<rosgraph_msgs::msg::Clock>(
    "/clock", 10, [&clock_count](const rosgraph_msgs::msg::Clock &) { clock_count++; });
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor watch_executor(executor_options);
  watch_executor.add_node(watcher);

  sim_man = std::make_unique<SimulationManager>(
    waiting_node, world_yaml.string(), data_dir.string(), plugins_yaml.string(), 100, 0.01, false,
    0);
  StartCatching();

  // the clock runs while the server waits
  auto deadline = std::chrono::steady_clock::now() + 10s;
  while (clock_count < 3 && std::chrono::steady_clock::now() < deadline) {
    watch_executor.spin_once(10ms);
  }
  ASSERT_GE(clock_count, 3);

  context->shutdown("test");

  EXPECT_TRUE(WaitForMainToReturn(10s));
  EXPECT_EQ(main_error, "");
  EXPECT_EQ(sim_man->world_, nullptr);
}

TEST_F(SimulationManagerTest, map_written_after_world_file_loads)
{
  std::ofstream(world_yaml.string()) << "layers:\n  - name: \"2d\"\n    map: \"map.yaml\"\n";
  sim_man = std::make_unique<SimulationManager>(
    node, world_yaml.string(), data_dir.string(), plugins_yaml.string(), 100, 0.01, false, 0);
  auto client = client_node->create_client<flatland_msgs::srv::SpawnModel>("spawn_model");
  StartCatching();

  std::this_thread::sleep_for(1500ms);
  ASSERT_FALSE(main_returned);
  fs::copy_file(data_dir / "map.png", tmp_dir / "map.png");
  fs::copy_file(data_dir / "map.yaml", tmp_dir / "map.yaml");

  EXPECT_TRUE(client->wait_for_service(10s));
  EXPECT_FALSE(main_returned);
}

// A map or model that never appears ends the server with an error
class MissingWorldEntityTest : public SimulationManagerTest,
                               public ::testing::WithParamInterface<std::string>
{
};

TEST_P(MissingWorldEntityTest, main_fails_after_timeout)
{
  std::ofstream(world_yaml.string()) << GetParam();
  sim_man = std::make_unique<SimulationManager>(
    node, world_yaml.string(), data_dir.string(), plugins_yaml.string(), 100, 0.01, false, 0);
  sim_man->world_load_timeout_ = 1.0;
  const auto start = std::chrono::steady_clock::now();
  StartCatching();

  ASSERT_TRUE(WaitForMainToReturn(10s));
  EXPECT_GE(std::chrono::steady_clock::now() - start, 1s);
  EXPECT_FALSE(main_result);
  EXPECT_EQ(main_error, "");
  EXPECT_EQ(sim_man->world_, nullptr);
}

INSTANTIATE_TEST_SUITE_P(
  WorldFile, MissingWorldEntityTest,
  ::testing::Values(
    "layers:\n  - name: \"2d\"\n    map: \"does_not_exist.yaml\"\n",
    "layers:\n  - name: \"2d\"\nmodels:\n  - name: m\n    model: \"does_not_exist.yaml\"\n"));

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
