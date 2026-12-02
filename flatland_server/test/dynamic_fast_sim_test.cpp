#include <flatland_server/timekeeper.h>
#include <flatland_server/world.h>
#include <gtest/gtest.h>

#include <memory>
#include <rclcpp/rclcpp.hpp>

using namespace flatland_server;

class DynamicFastSimTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node = rclcpp::Node::make_shared("test_dynamic_fast_sim");
    w = std::make_unique<World>(node);
    w->physics_velocity_iterations_ = 1;
    w->physics_position_iterations_ = 1;
  }

  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<World> w;
};

TEST_F(DynamicFastSimTest, slow_time_has_no_effect_until_initialized)
{
  w->SlowSimTime("amr1");

  EXPECT_FALSE(w->IsSimTimeSlow());
}

TEST_F(DynamicFastSimTest, step_size_follows_number_of_slow_agents)
{
  w->InitializeDynamicFastSim(0.03, 0.01, 3);
  EXPECT_FALSE(w->IsSimTimeSlow());

  w->SlowSimTime("amr1");
  EXPECT_TRUE(w->IsSimTimeSlow());
  EXPECT_DOUBLE_EQ(w->step_size_, 0.03);

  w->SlowSimTime("amr1");  // an agent counts once
  EXPECT_DOUBLE_EQ(w->step_size_, 0.03);

  w->SlowSimTime("amr2");
  EXPECT_DOUBLE_EQ(w->step_size_, 0.02);
  w->SlowSimTime("amr3");
  EXPECT_DOUBLE_EQ(w->step_size_, 0.02);

  w->SlowSimTime("amr4");  // above the threshold
  EXPECT_DOUBLE_EQ(w->step_size_, 0.01);

  for (const char * agent : {"amr1", "amr2", "amr3", "amr4"}) {
    EXPECT_TRUE(w->IsSimTimeSlow());
    w->FastSimTime(agent);
  }
  EXPECT_FALSE(w->IsSimTimeSlow());
}

TEST_F(DynamicFastSimTest, timekeeper_slow_time_is_temporary)
{
  Timekeeper timekeeper(node);
  timekeeper.SetMaxStepSize(0.1);

  timekeeper.SlowTime(0.02);
  EXPECT_DOUBLE_EQ(timekeeper.GetStepSize(), 0.02);
  EXPECT_DOUBLE_EQ(timekeeper.GetMaxStepSize(), 0.02);

  timekeeper.FastTime();
  EXPECT_DOUBLE_EQ(timekeeper.GetStepSize(), 0.1);
  EXPECT_DOUBLE_EQ(timekeeper.GetMaxStepSize(), 0.1);
}

TEST_F(DynamicFastSimTest, world_update_steps_with_slow_step_size)
{
  Timekeeper timekeeper(node);
  timekeeper.SetMaxStepSize(0.1);
  w->InitializeDynamicFastSim(0.03, 0.01, 3);

  w->Update(timekeeper);
  EXPECT_NEAR(timekeeper.GetSimTime().seconds(), 0.1, 1e-9);

  w->SlowSimTime("amr1");
  w->Update(timekeeper);
  EXPECT_NEAR(timekeeper.GetSimTime().seconds(), 0.13, 1e-9);

  w->FastSimTime("amr1");
  w->Update(timekeeper);
  EXPECT_NEAR(timekeeper.GetSimTime().seconds(), 0.23, 1e-9);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
