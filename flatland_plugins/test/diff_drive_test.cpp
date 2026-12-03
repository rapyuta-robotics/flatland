/*
 *  ______                   __  __              __
 * /\  _  \           __    /\ \/\ \            /\ \__
 * \ \ \L\ \  __  __ /\_\   \_\ \ \ \____    ___\ \ ,_\   ____
 *  \ \  __ \/\ \/\ \\/\ \  /'_` \ \ '__`\  / __`\ \ \/  /',__\
 *   \ \ \/\ \ \ \_/ |\ \ \/\ \L\ \ \ \L\ \/\ \L\ \ \ \_/\__, `\
 *    \ \_\ \_\ \___/  \ \_\ \___,_\ \_,__/\ \____/\ \__\/\____/
 *     \/_/\/_/\/__/    \/_/\/__,_ /\/___/  \/___/  \/__/\/___/
 * @copyright Copyright 2017 Avidbots Corp.
 * @name  diff_drive_test.cpp
 * @brief test diff drive plugin
 * @author Chunshang Li
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2017, Avidbots Corp.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *      copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Avidbots Corp. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#include <flatland_plugins/diff_drive.h>
#include <flatland_server/model_plugin.h>
#include <flatland_server/world.h>
#include <gtest/gtest.h>

#include <boost/filesystem.hpp>
#include <memory>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>

TEST(DiffDrivePluginTest, load_test)
{
  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("test_diff_drive_plugin");
  pluginlib::ClassLoader<flatland_server::ModelPlugin> loader(
    "flatland_server", "flatland_server::ModelPlugin");

  try {
    std::shared_ptr<flatland_server::ModelPlugin> plugin =
      loader.createSharedInstance("flatland_plugins::DiffDrive");
  } catch (pluginlib::PluginlibException & e) {
    FAIL() << "Failed to load diff drive Drive plugin. " << e.what();
  }
}

struct DriveNames
{
  std::string topic, header, child;
};

DriveNames LoadDrive(const std::string & world_file)
{
  auto node = rclcpp::Node::make_shared("test_diff_drive_namespace");
  auto world_yaml =
    boost::filesystem::path(__FILE__).parent_path() / "diff_drive_tests" / world_file;
  std::unique_ptr<flatland_server::World> w(
    flatland_server::World::MakeWorld(node, world_yaml.string()));
  EXPECT_EQ(w->plugin_manager_.model_plugins_.size(), 1UL);
  auto * drive =
    dynamic_cast<flatland_plugins::DiffDrive *>(w->plugin_manager_.model_plugins_.at(0).get());
  if (drive == nullptr) {
    ADD_FAILURE() << "not a DiffDrive";
    return {};
  }
  return {
    drive->twist_sub_->get_topic_name(), drive->odom_msg_.header.frame_id,
    drive->odom_msg_.child_frame_id};
}

// A namespace ending in '/' must not produce "//" in topics.
TEST(DiffDrivePluginTest, namespace_with_trailing_slash)
{
  auto n = LoadDrive("world.yaml");
  EXPECT_EQ(n.topic, "/amr1/cmd_vel");
  EXPECT_EQ(n.header, "amr1/odom");
  EXPECT_EQ(n.child, "amr1/base_link");
}

TEST(DiffDrivePluginTest, namespace_without_trailing_slash)
{
  auto n = LoadDrive("world_plain_ns.yaml");
  EXPECT_EQ(n.topic, "/robot1/cmd_vel");
  EXPECT_EQ(n.header, "odom");
  EXPECT_EQ(n.child, "robot1_base_link");
}

// Run all the tests that were declared with TEST()
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
