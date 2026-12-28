// Copyright 2026 Harshavardhan Coimbatore Sekar
// SPDX-License-Identifier: Apache-2.0
//
// Analytic IK follows the standard decoupled derivation for UR arms
// (K. P. Hawkins, "Analytic Inverse Kinematics for the Universal Robots UR-5/UR-10
// Arms", Georgia Tech, 2013; R. Keating, "UR5 Inverse Kinematics", JHU, 2016).
// Every solution is verified with forward kinematics before it is returned.
#include "ramp_core/ur_kinematics.hpp"

#include <algorithm>

namespace ramp
{

DHParams DHParams::UR5e()
{
  DHParams p;
  p.d = {0.1625, 0.0, 0.0, 0.1333, 0.0997, 0.0996};
  p.a = {0.0, -0.425, -0.3922, 0.0, 0.0, 0.0};
  p.alpha = {M_PI / 2.0, 0.0, 0.0, M_PI / 2.0, -M_PI / 2.0, 0.0};
  return p;
}

int URKinematics::IKSolutions::count() const
{
  return static_cast<int>(std::count(valid.begin(), valid.end(), true));
}

URKinematics::URKinematics(const DHParams & p)
: p_(p) {}

Iso3 URKinematics::dhTransform(double theta, double d, double a, double alpha)
{
  const double ct = std::cos(theta);
  const double st = std::sin(theta);
  const double ca = std::cos(alpha);
  const double sa = std::sin(alpha);
  Eigen::Matrix4d M;
  M << ct, -st * ca, st * sa, a * ct,
    st, ct * ca, -ct * sa, a * st,
    0.0, sa, ca, d,
    0.0, 0.0, 0.0, 1.0;
  Iso3 T;
  T.matrix() = M;
  return T;
}

Iso3 URKinematics::link(int i, double theta) const
{
  return dhTransform(theta, p_.d[i], p_.a[i], p_.alpha[i]);
}

Iso3 URKinematics::forward(const Joints & q) const
{
  Iso3 T = Iso3::Identity();
  for (int i = 0; i < 6; ++i) {
    T = T * link(i, q[i]);
  }
  return T;
}

std::array<Iso3, 7> URKinematics::frames(const Joints & q) const
{
  std::array<Iso3, 7> F;
  F[0] = Iso3::Identity();
  for (int i = 0; i < 6; ++i) {
    F[i + 1] = F[i] * link(i, q[i]);
  }
  return F;
}

URKinematics::IKSolutions URKinematics::inverse(const Iso3 & T06, double q6_when_singular) const
{
  IKSolutions out;
  out.valid.fill(false);

  const double a2 = p_.a[1];
  const double a3 = p_.a[2];
  const double d4 = p_.d[3];
  const double d6 = p_.d[5];

  const Vec3 P06 = T06.translation();
  const Vec3 P05 = T06 * Vec3(0.0, 0.0, -d6);
  const double r05 = std::hypot(P05.x(), P05.y());
  if (r05 < std::abs(d4)) {
    return out;  // wrist centre inside the shoulder cylinder: no solution
  }
  const double psi = std::atan2(P05.y(), P05.x());
  const double phi = std::acos(std::clamp(d4 / r05, -1.0, 1.0));
  const Eigen::Matrix3d R60 = T06.linear().transpose();  // rotation of T60 = inv(T06)

  for (int i1 = 0; i1 < 2; ++i1) {
    const double q1 = psi + (i1 == 0 ? phi : -phi) + M_PI / 2.0;
    const double s1 = std::sin(q1);
    const double c1 = std::cos(q1);

    const double c5 = (P06.x() * s1 - P06.y() * c1 - d4) / d6;
    if (std::abs(c5) > 1.0 + 1e-9) {
      continue;
    }
    const double q5a = std::acos(std::clamp(c5, -1.0, 1.0));

    for (int i5 = 0; i5 < 2; ++i5) {
      const double q5 = (i5 == 0) ? q5a : -q5a;
      const double s5 = std::sin(q5);
      double q6 = q6_when_singular;
      if (std::abs(s5) > 1e-9) {
        q6 = std::atan2(
          (-R60(1, 0) * s1 + R60(1, 1) * c1) / s5,
          (R60(0, 0) * s1 - R60(0, 1) * c1) / s5);
      }

      // Joints 2-4 have parallel axes (z1), so frame 4's origin expressed in frame 1
      // is a planar 2-link problem in the x1-y1 plane; d4 only shifts it along z1.
      const Iso3 T14 = link(0, q1).inverse() * T06 * link(5, q6).inverse() * link(4, q5).inverse();
      const Vec3 P14 = T14.translation();
      const double r14 = std::hypot(P14.x(), P14.y());
      if (r14 < 1e-12) {
        continue;
      }
      const double c3 = (r14 * r14 - a2 * a2 - a3 * a3) / (2.0 * a2 * a3);
      if (std::abs(c3) > 1.0 + 1e-9) {
        continue;
      }
      const double q3a = std::acos(std::clamp(c3, -1.0, 1.0));

      for (int i3 = 0; i3 < 2; ++i3) {
        const double q3 = (i3 == 0) ? q3a : -q3a;
        const double q2 = std::atan2(P14.y(), P14.x()) -
          std::atan2(a3 * std::sin(q3), a2 + a3 * std::cos(q3));
        const Iso3 T34 = link(2, q3).inverse() * link(1, q2).inverse() * T14;
        const double q4 = std::atan2(T34.matrix()(1, 0), T34.matrix()(0, 0));

        const int b = 4 * i1 + 2 * i5 + i3;
        Joints q = {wrapAngle(q1), wrapAngle(q2), wrapAngle(q3),
          wrapAngle(q4), wrapAngle(q5), wrapAngle(q6)};
        const Iso3 Tc = forward(q);
        const double ep = (Tc.translation() - T06.translation()).norm();
        const double er = (Tc.linear() - T06.linear()).norm();
        if (ep < 1e-6 && er < 1e-6) {
          out.q[b] = q;
          out.valid[b] = true;
        }
      }
    }
  }
  return out;
}

Eigen::Matrix<double, 6, 6> URKinematics::jacobian(const Joints & q) const
{
  const auto F = frames(q);
  const Vec3 on = F[6].translation();
  Eigen::Matrix<double, 6, 6> J;
  for (int i = 0; i < 6; ++i) {
    const Vec3 z = F[i].linear().col(2);
    const Vec3 o = F[i].translation();
    J.block<3, 1>(0, i) = z.cross(on - o);
    J.block<3, 1>(3, i) = z;
  }
  return J;
}

double URKinematics::manipulability(const Joints & q) const
{
  return std::abs(jacobian(q).determinant());
}

}  // namespace ramp
