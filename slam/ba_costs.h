// Reprojection cost functions with analytic Jacobians and the SE(3) pose manifold used by the
// Ceres optimizer (slam/optimizer.cpp). Checked against numeric differentiation in tests/test_m1.
#ifndef LIGHT_SLAM_BA_COSTS_H
#define LIGHT_SLAM_BA_COSTS_H

#include <ceres/ceres.h>

#include "camera.h"
#include "geometry.h"

namespace ls {
namespace ba {

// Pose block: [tx ty tz qx qy qz qw] for T_cw. Tangent: right perturbation
// R <- R Exp(dtheta), t <- t + dt; tangent order (dt, dtheta). Cost functions write their
// Jacobian w.r.t. the tangent into the first 6 columns of the 7-column ambient Jacobian (the
// 7th is zero) and PlusJacobian is [I6; 0] (VINS-style lift).
class PoseManifold : public ceres::Manifold {
public:
    int AmbientSize() const override { return 7; }
    int TangentSize() const override { return 6; }
    bool Plus(const double *x, const double *d, double *y) const override
    {
        Eigen::Map<const Eigen::Vector3d> t(x), dt(d), dth(d + 3);
        Eigen::Map<const Eigen::Quaterniond> q(x + 3);
        Eigen::Map<Eigen::Vector3d> ty(y);
        Eigen::Map<Eigen::Quaterniond> qy(y + 3);
        ty = t + dt;
        const double th = dth.norm();
        Eigen::Quaterniond dq = th < 1e-12 ? Eigen::Quaterniond(1, dth.x() / 2, dth.y() / 2, dth.z() / 2)
                                           : Eigen::Quaterniond(Eigen::AngleAxisd(th, dth / th));
        qy = (q * dq).normalized();
        return true;
    }
    bool PlusJacobian(const double *, double *J) const override
    {
        Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> M(J);
        M.setZero();
        M.topRows<6>().setIdentity();
        return true;
    }
    bool Minus(const double *y, const double *x, double *d) const override
    {
        Eigen::Map<const Eigen::Vector3d> ty(y), tx(x);
        Eigen::Map<const Eigen::Quaterniond> qy(y + 3), qx(x + 3);
        Eigen::Map<Eigen::Vector3d> dt(d), dth(d + 3);
        dt = ty - tx;
        const Eigen::AngleAxisd aa(qx.conjugate() * qy);
        dth = aa.angle() * aa.axis();
        return true;
    }
    bool MinusJacobian(const double *, double *J) const override
    {
        Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> M(J);
        M.setZero();
        M.leftCols<6>().setIdentity();
        return true;
    }
};

struct Proj {
    Vec2 u;
    double inv_s, fx, fy, cx, cy;
    Proj(const Vec2 &u, double inv_s, const PinholeCamera &c) : u(u), inv_s(inv_s), fx(c.fx), fy(c.fy), cx(c.cx), cy(c.cy) {}
    // residual and d r / d Xc (2x3)
    void eval(const Vec3 &Xc, double *r, Eigen::Matrix<double, 2, 3> *J) const
    {
        const double iz = 1.0 / Xc.z();
        r[0] = (fx * Xc.x() * iz + cx - u.x()) * inv_s;
        r[1] = (fy * Xc.y() * iz + cy - u.y()) * inv_s;
        if (J) {
            *J << fx * iz, 0, -fx * Xc.x() * iz * iz, 0, fy * iz, -fy * Xc.y() * iz * iz;
            *J *= inv_s;
        }
    }
};

inline void pose_of(const double *x, Mat3 *R, Vec3 *t)
{
    *t = Vec3(x[0], x[1], x[2]);
    *R = Eigen::Quaterniond(x[6], x[3], x[4], x[5]).toRotationMatrix();
}

using RowJ = Eigen::Matrix<double, 2, 7, Eigen::RowMajor>;

// d Xc / d (dt, dtheta) for Xc = R Xw + t with R <- R Exp(dtheta)
inline void put_pose_jac(const Eigen::Matrix<double, 2, 3> &Jp, const Mat3 &R, const Vec3 &Xw, double *out)
{
    Eigen::Map<RowJ> J(out);
    J.leftCols<3>() = Jp;
    J.block<2, 3>(0, 3) = -Jp * R * skew(Xw);
    J.col(6).setZero();
}

class ReprojXYZ : public ceres::SizedCostFunction<2, 7, 3> {
public:
    explicit ReprojXYZ(const Proj &p) : p_(p) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        Mat3 R;
        Vec3 t;
        pose_of(x[0], &R, &t);
        const Vec3 Xw(x[1][0], x[1][1], x[1][2]);
        const Vec3 Xc = R * Xw + t;
        if (Xc.z() < 1e-9) return false;
        Eigen::Matrix<double, 2, 3> Jp;
        p_.eval(Xc, r, J ? &Jp : nullptr);
        if (J) {
            if (J[0]) put_pose_jac(Jp, R, Xw, J[0]);
            if (J[1]) {
                Eigen::Map<Eigen::Matrix<double, 2, 3, Eigen::RowMajor>> JX(J[1]);
                JX = Jp * R;
            }
        }
        return true;
    }

private:
    Proj p_;
};

class ReprojFixedPoint : public ceres::SizedCostFunction<2, 7> {
public:
    ReprojFixedPoint(const Proj &p, const Vec3 &X) : p_(p), X_(X) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        Mat3 R;
        Vec3 t;
        pose_of(x[0], &R, &t);
        const Vec3 Xc = R * X_ + t;
        if (Xc.z() < 1e-9) return false;
        Eigen::Matrix<double, 2, 3> Jp;
        p_.eval(Xc, r, J ? &Jp : nullptr);
        if (J && J[0]) put_pose_jac(Jp, R, X_, J[0]);
        return true;
    }

private:
    Proj p_;
    Vec3 X_;
};

// point = host bearing b / rho in the host camera; blocks: host pose, target pose, rho
class ReprojInvDepth : public ceres::SizedCostFunction<2, 7, 7, 1> {
public:
    ReprojInvDepth(const Proj &p, const Vec3 &b) : p_(p), b_(b) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        Mat3 Rh, R;
        Vec3 th, t;
        pose_of(x[0], &Rh, &th);
        pose_of(x[1], &R, &t);
        const double rho = x[2][0];
        const Vec3 Xh = b_ / rho;
        const Vec3 v = Rh.transpose() * (Xh - th);  // world point
        const Vec3 Xc = R * v + t;
        if (Xc.z() < 1e-9) return false;
        Eigen::Matrix<double, 2, 3> Jp;
        p_.eval(Xc, r, J ? &Jp : nullptr);
        if (!J) return true;
        const Mat3 RRh = R * Rh.transpose();
        if (J[0]) {
            Eigen::Map<RowJ> Jh(J[0]);
            Jh.leftCols<3>() = -Jp * RRh;
            Jh.block<2, 3>(0, 3) = Jp * R * skew(v);
            Jh.col(6).setZero();
        }
        if (J[1]) put_pose_jac(Jp, R, v, J[1]);
        if (J[2]) {
            Eigen::Map<Eigen::Vector2d> Jr(J[2]);
            Jr = Jp * RRh * (-b_ / (rho * rho));
        }
        return true;
    }

private:
    Proj p_;
    Vec3 b_;
};

struct PoseBlock {
    double x[7];  // t, q (x y z w)
    void set(const SE3 &T)
    {
        const Eigen::Quaterniond qq = T.q();
        x[0] = T.t.x(), x[1] = T.t.y(), x[2] = T.t.z();
        x[3] = qq.x(), x[4] = qq.y(), x[5] = qq.z(), x[6] = qq.w();
    }
    SE3 get() const
    {
        SE3 T = SE3::from_qt(Eigen::Quaterniond(x[6], x[3], x[4], x[5]), Vec3(x[0], x[1], x[2]));
        T.orthonormalize();
        return T;
    }
};

}  // namespace ba
}  // namespace ls
#endif
