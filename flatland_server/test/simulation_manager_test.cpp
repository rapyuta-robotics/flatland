#include <flatland_server/simulation_manager.h>
#include <gtest/gtest.h>

#include <boost/filesystem.hpp>
#include <chrono>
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

  fs::path data_dir;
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

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
