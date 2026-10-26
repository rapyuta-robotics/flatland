// BaseModelDrive inside a flatland world: what the plugin publishes as odometry and as ground truth when the parameter
// file has an odometry_scale other than 1 (made-up values, test/base_model_drive_tests/scaled.params.yaml).
//
//  - the odometry twist is the true body velocity divided by s (linear), the angular rate and the orientation are not scaled;
//  - the odometry position is the first position plus the true displacement divided by s;
//  - the TwistStamped topic carries the same divided linear velocity and the unscaled angular rate;
//  - the published yaw (odometry and ground truth) is the yaw integrated from the model's unscaled yaw rate;
//  - the ground truth is the true motion, unscaled, and equals what the model (an independent Shaper) gives: the other
//    terms of the file act once and odometry_scale does not leak into the motion;
//  - a restart of simulated time resets the model and the odometry origin.
#include <flatland_plugins/base_model_drive.h>
#include <flatland_server/model_plugin.h>
#include <flatland_server/timekeeper.h>
#include <flatland_server/world.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TwistStamped.h>
#include <gtest/gtest.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf/tf.h>

#include <boost/filesystem.hpp>
#include <boost/make_shared.hpp>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <vector>

namespace fs = boost::filesystem;
using flatland_plugins::BaseModelDrive;
namespace bm = flatland_plugins::base_model;

namespace {

constexpr double kScale = 0.98;  // odometry_scale of scaled.params.yaml
constexpr double kDt = 0.02;

struct Sample {
  nav_msgs::Odometry odom, truth;
  geometry_msgs::TwistStamped twist;
  double model_v, model_w;  // the model's own output for the step
  double model_yaw;         // the yaw integrated from the model's unscaled yaw rate
};

class BaseModelDriveTest : public ::testing::Test {
 public:
  fs::path dir_;
  flatland_server::Timekeeper timekeeper_;
  flatland_server::World* world_ = nullptr;
  BaseModelDrive* plugin_ = nullptr;
  ros::NodeHandle nh_;
  ros::Subscriber odom_sub_, truth_sub_, twist_sub_;
  geometry_msgs::TwistStamped last_twist_;
  int twist_count_ = 0;
  double model_yaw_ = 0.0;  // the initial pose of the world has yaw 0
  nav_msgs::Odometry last_odom_, last_truth_;
  int odom_count_ = 0, truth_count_ = 0, steps_ = 0;
  std::unique_ptr<bm::Shaper> model_;

  void SetUp() override {
    dir_ = fs::path(__FILE__).parent_path() / "base_model_drive_tests";
    setenv("BASE_MODEL_DRIVE_TEST_PARAMS",
           (dir_ / "scaled.params.yaml").string().c_str(), 1);
    timekeeper_.SetMaxStepSize(kDt);
    const std::string d = dir_.string() + "/";
    world_ = flatland_server::World::MakeWorld(
        d + "scaled.world.yaml", d, d + "scaled.world_plugins.yaml");
    world_->LoadWorldEntities();
    plugin_ = dynamic_cast<BaseModelDrive*>(
        world_->plugin_manager_.model_plugins_[0].get());
    ASSERT_NE(plugin_, nullptr);
    // an independent model of the same file
    model_.reset(new bm::Shaper(
        bm::LoadParamFile((dir_ / "scaled.params.yaml").string()).params));
    const std::string ns = plugin_->GetModel()->GetNameSpace();
    const std::string prefix = ns.empty() ? "" : ns + "/";
    odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(
        "/" + prefix + "odom_out", 10,
        [this](const nav_msgs::OdometryConstPtr& m) {
          last_odom_ = *m;
          ++odom_count_;
        });
    truth_sub_ = nh_.subscribe<nav_msgs::Odometry>(
        "/" + prefix + "gt_out", 10,
        [this](const nav_msgs::OdometryConstPtr& m) {
          last_truth_ = *m;
          ++truth_count_;
        });
    twist_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>(
        "/" + prefix + "twist_out", 10,
        [this](const geometry_msgs::TwistStampedConstPtr& m) {
          last_twist_ = *m;
          ++twist_count_;
        });
    // wait for the connections: the plugin's publishers have a queue of one
    ros::WallTime end = ros::WallTime::now() + ros::WallDuration(10.0);
    while ((odom_sub_.getNumPublishers() < 1 ||
            truth_sub_.getNumPublishers() < 1 ||
            twist_sub_.getNumPublishers() < 1) &&
           ros::WallTime::now() < end) {
      ros::spinOnce();
      ros::WallDuration(0.01).sleep();
    }
    ASSERT_GE(odom_sub_.getNumPublishers(), 1u);
    ASSERT_GE(truth_sub_.getNumPublishers(), 1u);
    ASSERT_GE(twist_sub_.getNumPublishers(), 1u);
  }

  void TearDown() override { delete world_; }

  void Command(double v, double w) {
    geometry_msgs::Twist t;
    t.linear.x = v;
    t.angular.z = w;
    plugin_->TwistCallback(boost::make_shared<geometry_msgs::Twist>(t));
  }

  // One world step with `timekeeper`, then wait until both messages of the step arrived.
  Sample Step(flatland_server::Timekeeper& timekeeper, double cmd_v,
              double cmd_w, bool track_model = true) {
    Sample s{};
    Command(cmd_v, cmd_w);
    if (track_model) {
      model_->Step(cmd_v, cmd_w, kDt, s.model_v, s.model_w);
      model_yaw_ += s.model_w * kDt;
    }
    s.model_yaw = model_yaw_;
    world_->Update(timekeeper);
    ++steps_;
    ros::WallTime end = ros::WallTime::now() + ros::WallDuration(5.0);
    while ((odom_count_ < steps_ || truth_count_ < steps_ ||
            twist_count_ < steps_) &&
           ros::WallTime::now() < end) {
      ros::spinOnce();
      ros::WallDuration(0.0005).sleep();
    }
    EXPECT_EQ(odom_count_, steps_);
    EXPECT_EQ(truth_count_, steps_);
    EXPECT_EQ(twist_count_, steps_);
    s.odom = last_odom_;
    s.truth = last_truth_;
    s.twist = last_twist_;
    return s;
  }

  std::vector<Sample> Drive() {
    std::vector<Sample> out;
    for (int k = 0; k < 60; ++k) out.push_back(Step(timekeeper_, 1.0, 0.8));
    for (int k = 0; k < 40; ++k) out.push_back(Step(timekeeper_, 0.4, -0.5));
    return out;
  }
};

double Yaw(const nav_msgs::Odometry& m) {
  return tf::getYaw(m.pose.pose.orientation);
}

}  // namespace

TEST_F(BaseModelDriveTest, OdometryIsTheGroundTruthMotionDividedByTheScale) {
  const std::vector<Sample> run = Drive();
  const double x0 = run[0].truth.pose.pose.position.x,
               y0 = run[0].truth.pose.pose.position.y;
  double truth_path = 0.0, odom_path = 0.0, max_v = 0.0;
  for (size_t k = 0; k < run.size(); ++k) {
    const Sample& s = run[k];
    // twist: linear divided by s, the angular rate untouched
    EXPECT_NEAR(s.odom.twist.twist.linear.x,
                s.truth.twist.twist.linear.x / kScale, 1e-12);
    EXPECT_EQ(s.odom.twist.twist.angular.z, s.truth.twist.twist.angular.z);
    EXPECT_EQ(s.odom.twist.twist.linear.y, 0.0);
    // position: the first position plus the true displacement divided by s
    EXPECT_NEAR(s.odom.pose.pose.position.x,
                x0 + (s.truth.pose.pose.position.x - x0) / kScale, 1e-9);
    EXPECT_NEAR(s.odom.pose.pose.position.y,
                y0 + (s.truth.pose.pose.position.y - y0) / kScale, 1e-9);
    // orientation unscaled
    EXPECT_EQ(s.odom.pose.pose.orientation.z, s.truth.pose.pose.orientation.z);
    EXPECT_EQ(s.odom.pose.pose.orientation.w, s.truth.pose.pose.orientation.w);
    // the TwistStamped topic: the speed along the heading as stock DiffDrive computes it, divided once; the angular
    // rate unscaled
    const double heading = Yaw(s.truth);
    const double true_speed = std::cos(heading) * s.truth.twist.twist.linear.x +
                              std::sin(heading) * s.truth.twist.twist.linear.y;
    EXPECT_NEAR(s.twist.twist.linear.x, true_speed / kScale, 1e-6);
    EXPECT_EQ(s.twist.twist.angular.z, s.truth.twist.twist.angular.z);
    // the yaw of both messages is the integral of the model's UNSCALED yaw rate (float32 accumulation over 100 steps
    // is about 1e-5 rad; scaling the angle by 1/s would be 1e-2 rad after 0.8 rad)
    EXPECT_NEAR(Yaw(s.truth), s.model_yaw, 1e-4);
    EXPECT_NEAR(Yaw(s.odom), s.model_yaw, 1e-4);
    // nothing scaled twice, and the ground truth is the model's motion: the
    // linear speed is the model's output (v_scale in it, odometry_scale not),
    // the odometry is that divided once
    // (the local linear velocity is projected on the heading after the step: a relative cos(w dt) - 1 <= 1e-4 here;
    // a leak of odometry_scale would be 2 %)
    EXPECT_NEAR(s.truth.twist.twist.linear.x, s.model_v, 2e-4);
    EXPECT_NEAR(s.truth.twist.twist.angular.z, s.model_w, 1e-5);
    EXPECT_NEAR(s.odom.twist.twist.linear.x, s.model_v / kScale, 2e-4);
    max_v = std::max(max_v, std::fabs(s.truth.twist.twist.linear.x));
    if (k > 0) {
      truth_path += std::hypot(
          s.truth.pose.pose.position.x - run[k - 1].truth.pose.pose.position.x,
          s.truth.pose.pose.position.y - run[k - 1].truth.pose.pose.position.y);
      odom_path += std::hypot(
          s.odom.pose.pose.position.x - run[k - 1].odom.pose.pose.position.x,
          s.odom.pose.pose.position.y - run[k - 1].odom.pose.pose.position.y);
    }
  }
  EXPECT_GT(max_v, 0.5);          // the robot did move
  EXPECT_GT(truth_path, 1.0);
  EXPECT_NEAR(odom_path * kScale, truth_path, 1e-9);
  // the heading of the odometry path is the true heading
  EXPECT_NEAR(
      std::atan2(run.back().odom.pose.pose.position.y - y0,
                 run.back().odom.pose.pose.position.x - x0),
      std::atan2(run.back().truth.pose.pose.position.y - y0,
                 run.back().truth.pose.pose.position.x - x0),
      1e-9);
}

TEST_F(BaseModelDriveTest, TheGroundTruthIsTheTrueMotion) {
  // the true path length over the run is what the model's speed integrates to (Box2D steps explicit Euler)
  const std::vector<Sample> run = Drive();
  double model_path = 0.0, truth_path = 0.0;
  for (size_t k = 1; k < run.size(); ++k) {
    model_path += run[k].model_v * kDt;
    truth_path += std::hypot(
        run[k].truth.pose.pose.position.x - run[k - 1].truth.pose.pose.position.x,
        run[k].truth.pose.pose.position.y - run[k - 1].truth.pose.pose.position.y);
  }
  // an arc: chord shorter than arc by well under 1 %, but a scale of 0.98 would be 2 %
  EXPECT_NEAR(truth_path / model_path, 1.0, 0.005);
  EXPECT_NEAR(Yaw(run.back().truth), Yaw(run.back().odom), 1e-12);
}

TEST_F(BaseModelDriveTest, ARestartOfSimulatedTimeResetsTheModelAndTheOdometryOrigin) {
  const std::vector<Sample> run = Drive();
  const double x0 = run[0].truth.pose.pose.position.x;
  const Sample& end = run.back();
  ASSERT_GT(end.truth.pose.pose.position.x - x0, 0.3);
  // without a reset the odometry would still sit at x0 + (gt - x0) / s
  const double stale = x0 + (end.truth.pose.pose.position.x - x0) / kScale;
  // a fresh clock starts at 0: the plugin sees time go back
  flatland_server::Timekeeper restarted;
  restarted.SetMaxStepSize(kDt);
  model_->Reset();
  Sample s = Step(restarted, 0.0, 0.0);
  // the model is at rest after the reset, so the body stopped where it was
  EXPECT_EQ(s.truth.twist.twist.linear.x, 0.0);
  EXPECT_NEAR(s.truth.pose.pose.position.x, end.truth.pose.pose.position.x, 1e-3);
  // the odometry restarts at the true position: no memory of the old origin
  EXPECT_NEAR(s.odom.pose.pose.position.x, s.truth.pose.pose.position.x, 1e-12);
  EXPECT_NEAR(s.odom.pose.pose.position.y, s.truth.pose.pose.position.y, 1e-12);
  EXPECT_GT(std::fabs(stale - s.truth.pose.pose.position.x), 0.005);
  // and from there on the scaled integration continues from the new origin
  const double ox = s.truth.pose.pose.position.x;
  Sample t{};
  for (int k = 0; k < 30; ++k) t = Step(restarted, 1.0, 0.0);
  EXPECT_NEAR(t.odom.pose.pose.position.x, ox + (t.truth.pose.pose.position.x - ox) / kScale, 1e-9);
  EXPECT_GT(t.truth.pose.pose.position.x - ox, 0.05);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "base_model_drive_test");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
