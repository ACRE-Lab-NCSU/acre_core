/**
 *  @file test_dynamics.cpp
 *  @brief Unit tests for the acre_core dynamics models.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "acre_core/dynamics/unicycle.hpp"

using namespace acre_core;

namespace {

nav_msgs::msg::Odometry make_odom(double x, double y, double yaw,
                                  double vx_body = 0.0, double vy_body = 0.0, double wz = 0.0)
{
  nav_msgs::msg::Odometry odom;
  odom.pose.pose.position.x = x;
  odom.pose.pose.position.y = y;
  odom.pose.pose.orientation.z = std::sin(yaw / 2.0);
  odom.pose.pose.orientation.w = std::cos(yaw / 2.0);
  odom.twist.twist.linear.x = vx_body;
  odom.twist.twist.linear.y = vy_body;
  odom.twist.twist.angular.z = wz;
  return odom;
}

std::vector<std::shared_ptr<DynamicsModel>> all_models()
{
  // Add new models here so they get the shared checks below
  return {std::make_shared<Unicycle>(0.15)};
}

}  // namespace

// ---------------------------------------------------------------------------
// Checks every model must pass
// ---------------------------------------------------------------------------

TEST(AllModels, DimensionsAreConsistent)
{
  for (const auto& model : all_models()) {
    Eigen::VectorXd x = model->state_from_odom(make_odom(0.3, -0.7, 1.1, 0.2, 0.1, 0.3));
    ASSERT_EQ(x.size(), model->state_dim());
    EXPECT_EQ(model->f(x).size(), model->state_dim());
    EXPECT_EQ(model->g(x).rows(), model->state_dim());
    EXPECT_EQ(model->g(x).cols(), model->input_dim());
    EXPECT_EQ(model->query_jacobian(x).rows(), 3);
    EXPECT_EQ(model->query_jacobian(x).cols(), model->state_dim());
    EXPECT_EQ(model->query_input_matrix(x).cols(), model->input_dim());
  }
}

TEST(AllModels, QueryJacobianMatchesFiniteDifference)
{
  const double eps = 1e-6;
  for (const auto& model : all_models()) {
    Eigen::VectorXd x = model->state_from_odom(make_odom(0.3, -0.7, 1.1, 0.2, 0.1, 0.3));
    Eigen::MatrixXd J = model->query_jacobian(x);
    for (int i = 0; i < model->state_dim(); ++i) {
      Eigen::VectorXd dx = Eigen::VectorXd::Zero(model->state_dim());
      dx(i) = eps;
      Eigen::Vector3d fd = (model->query_point(x + dx) - model->query_point(x - dx)) / (2.0 * eps);
      EXPECT_TRUE(J.col(i).isApprox(fd, 1e-6) || (J.col(i) - fd).norm() < 1e-8)
          << "column " << i << " of state_dim " << model->state_dim();
    }
  }
}

TEST(AllModels, InputTwistRoundTrips)
{
  for (const auto& model : all_models()) {
    Eigen::VectorXd x = model->state_from_odom(make_odom(0.3, -0.7, 1.1, 0.2, 0.1, 0.3));
    Eigen::VectorXd u = Eigen::VectorXd::LinSpaced(model->input_dim(), 0.1, 0.4);
    Eigen::VectorXd u_back = model->input_from_twist(x, model->twist_from_input(x, u));
    EXPECT_TRUE(u_back.isApprox(u, 1e-9)) << "state_dim " << model->state_dim();
  }
}

TEST(AllModels, QueryRelativeDegreeMatchesInputMatrix)
{
  // Relative degree 1 <=> the input moves the query point directly
  for (const auto& model : all_models()) {
    Eigen::VectorXd x = model->state_from_odom(make_odom(0.3, -0.7, 1.1));
    const bool direct = model->query_input_matrix(x).norm() > 1e-12;
    EXPECT_EQ(direct, model->query_relative_degree() == 1) << "state_dim " << model->state_dim();
  }
}

// ---------------------------------------------------------------------------
// Unicycle
// ---------------------------------------------------------------------------

TEST(Unicycle, RejectsNonPositiveLookahead)
{
  EXPECT_THROW(Unicycle(0.0), std::invalid_argument);
  EXPECT_THROW(Unicycle(-0.1), std::invalid_argument);
}

TEST(Unicycle, StateFromOdomExtractsYaw)
{
  Eigen::VectorXd x = Unicycle(0.15).state_from_odom(make_odom(1.0, 2.0, M_PI / 4.0));
  EXPECT_NEAR(x(0), 1.0, 1e-12);
  EXPECT_NEAR(x(1), 2.0, 1e-12);
  EXPECT_NEAR(x(2), M_PI / 4.0, 1e-12);
}

TEST(Unicycle, PointVelocityInverseRoundTrips)
{
  Unicycle model(0.15);
  Eigen::VectorXd x(3);
  x << 0.0, 0.0, 0.8;
  Eigen::Vector2d s_dot(0.2, -0.1);

  Eigen::VectorXd u = model.input_from_point_velocity(x, s_dot);
  Eigen::Vector3d p_dot = model.query_input_matrix(x) * u;
  EXPECT_NEAR(p_dot(0), s_dot(0), 1e-12);
  EXPECT_NEAR(p_dot(1), s_dot(1), 1e-12);
}
