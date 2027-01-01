// Reprojection cost functions with analytic Jacobians and the SE(3) pose manifold used by the
// Ceres optimizer (slam/optimizer.cpp). Checked against numeric differentiation in tests/test_m1.
#ifndef LIGHT_SLAM_BA_COSTS_H
#define LIGHT_SLAM_BA_COSTS_H

#include <ceres/ceres.h>

#include "camera.h"
#include "geometry.h"
#include "imu.h"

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
    bool spherical;
    Vec3 obs, e1, e2;
    double fs, shift_x;
    Proj(const Vec2 &u, double inv_s, const PinholeCamera &c, double shift_x = 0.0)
        : u(u), inv_s(inv_s), fx(c.fx), fy(c.fy), cx(c.cx), cy(c.cy), spherical(c.spherical_residual()),
          fs(std::sqrt(fx * fy)), shift_x(shift_x)
    {
        if (!spherical) return;
        obs = Vec3((u.x() - cx) / fx, (u.y() - cy) / fy, 1.0).normalized();
        const double exn = std::hypot(obs.x(), obs.z());
        if (exn > 1e-9) e1 = Vec3(obs.z(), 0.0, -obs.x()) / exn;
        else e1 = Vec3::UnitX();
        e2 = obs.cross(e1);
    }
    // residual and d r / d Xc (2x3)
    void eval(const Vec3 &point, double *r, Eigen::Matrix<double, 2, 3> *J) const
    {
        Vec3 Xc = point;
        if (shift_x != 0) Xc.x() += shift_x;
        if (spherical) {
            const double n = Xc.norm();
            const Vec3 ray = Xc / n;
            const double scale = fs * inv_s;
            r[0] = e1.dot(ray) * scale;
            r[1] = e2.dot(ray) * scale;
            if (J) {
                const Mat3 D = (Mat3::Identity() - ray * ray.transpose()) / n;
                J->row(0) = (e1.transpose() * D) * scale;
                J->row(1) = (e2.transpose() * D) * scale;
            }
            return;
        }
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

// point at infinity (unit world bearing d_): Xc = R * d_, zero translation Jacobian
class ReprojBearingOnly : public ceres::SizedCostFunction<2, 7> {
public:
    ReprojBearingOnly(const Proj &p, const Vec3 &d) : p_(p), d_(d) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        Mat3 R;
        Vec3 t;
        pose_of(x[0], &R, &t);
        const Vec3 Xc = R * d_;
        if (Xc.z() < 1e-9) return false;
        Eigen::Matrix<double, 2, 3> Jp;
        p_.eval(Xc, r, J ? &Jp : nullptr);
        if (J && J[0]) {
            Eigen::Map<RowJ> Jm(J[0]);
            Jm.leftCols<3>().setZero();
            Jm.block<2, 3>(0, 3) = -Jp * R * skew(d_);
            Jm.col(6).setZero();
        }
        return true;
    }

private:
    Proj p_;
    Vec3 d_;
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

// Virtual right observation in the inverse-depth host, where the left ray is fixed.
class ReprojHostDepth : public ceres::SizedCostFunction<2, 1> {
public:
    ReprojHostDepth(const Proj &p, const Vec3 &b) : p_(p), b_(b) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        const double rho = x[0][0];
        if (rho <= 0) return false;
        Eigen::Matrix<double, 2, 3> Jp;
        p_.eval(b_ / rho, r, J && J[0] ? &Jp : nullptr);
        if (J && J[0]) {
            Eigen::Map<Vec2> jr(J[0]);
            jr = Jp * (-b_ / (rho * rho));
        }
        return true;
    }

private:
    Proj p_;
    Vec3 b_;
};

// IMU factor between keyframes i and j (M3 step 4): blocks pose_i (T_cw), vb_i [v, b_a, b_g],
// pose_j, vb_j. Body states from the camera poses, T_wb = T_cw^-1 T_cb; the body residual and
// Jacobian are slam/imu.h imu_residual, chained to the camera tangent (dt, dtheta) with
// R_cw <- R_cw Exp(dtheta), t <- t + dt:
//   phi = -R_cb^T R_cw dtheta,   p_wb = R_cw^T (t_cb - t)  =>  dp_wb = -R_cw^T dt + [p_wb]x dtheta.
// Checked against numeric differentiation in tests/test_m3.
class ImuCost : public ceres::SizedCostFunction<15, 7, 9, 7, 9> {
public:
    ImuCost(const ImuPreint &pre, const SE3 &T_bc, const Vec3 &G) : pre_(pre), T_cb_(T_bc.inv()), G_(G) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        ImuState s[2];
        Mat3 Rc[2];
        Vec3 w[2];
        for (int k = 0; k < 2; k++) {
            Vec3 t;
            pose_of(x[2 * k], &Rc[k], &t);
            w[k] = T_cb_.t - t;
            s[k].R = Rc[k].transpose() * T_cb_.R;
            s[k].p = Rc[k].transpose() * w[k];
            const double *vb = x[2 * k + 1];
            s[k].v = Vec3(vb[0], vb[1], vb[2]);
            s[k].ba = Vec3(vb[3], vb[4], vb[5]);
            s[k].bg = Vec3(vb[6], vb[7], vb[8]);
        }
        Vec15 res;
        Mat15x30 Jb;
        imu_residual(pre_, s[0], s[1], G_, &res, J ? &Jb : nullptr);
        for (int k = 0; k < 15; k++) r[k] = res[k];
        if (!J) return true;
        for (int k = 0; k < 2; k++) {
            const int c = 15 * k;
            if (J[2 * k]) {
                Eigen::Map<Eigen::Matrix<double, 15, 7, Eigen::RowMajor>> Jp(J[2 * k]);
                Jp.setZero();
                // d phi / d dtheta = -R_cb^T R_cw ; d p / d dt = -R_cw^T ; d p / d dtheta = [R_cw^T w]x
                Jp.block<15, 3>(0, 0) = Jb.block<15, 3>(0, c + 3) * (-Rc[k].transpose());
                Jp.block<15, 3>(0, 3) = Jb.block<15, 3>(0, c) * (-T_cb_.R.transpose() * Rc[k]) + Jb.block<15, 3>(0, c + 3) * skew(s[k].p);
            }
            if (J[2 * k + 1]) {
                Eigen::Map<Eigen::Matrix<double, 15, 9, Eigen::RowMajor>> Jv(J[2 * k + 1]);
                Jv = Jb.block<15, 9>(0, c + 6);
            }
        }
        return true;
    }

private:
    ImuPreint pre_;
    SE3 T_cb_;
    Vec3 G_;
};

// zero-velocity prior on a [v, b_a, b_g] block (ZUPT, M3 step 4c): r = v / sigma
class ZeroVelCost : public ceres::SizedCostFunction<3, 9> {
public:
    explicit ZeroVelCost(double sigma) : w_(1.0 / sigma) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        for (int k = 0; k < 3; k++) r[k] = w_ * x[0][k];
        if (J && J[0]) {
            Eigen::Map<Eigen::Matrix<double, 3, 9, Eigen::RowMajor>> M(J[0]);
            M.setZero();
            M.leftCols<3>() = w_ * Mat3::Identity();
        }
        return true;
    }

private:
    double w_;
};

// Wheel odometry + non-holonomic soft velocity constraint (M5, ground robot):
//   v_base = R_bi * R_bc * R_cw * v_w
//   v_pred = [vx - wz * p_bi.y,  wz * p_bi.x,  0]^T  (forward wheel speed + lever arm + vy=vz=0)
//   r = diag(1/sigma_v, 1/sigma_nh, 1/sigma_nh) * (v_base - v_pred)
// PoseManifold tangent order: (dt, dtheta), R_cw <- R_cw Exp(dtheta).
class WheelVelCost : public ceres::SizedCostFunction<3, 7, 9> {
public:
    WheelVelCost(const SE3 &T_bi, const Mat3 &R_bc, double vx, double wz, double sigma_v, double sigma_nh)
        : R_bic_(T_bi.R * R_bc),
          v_pred_(vx - wz * T_bi.t.y(), wz * T_bi.t.x(), 0.0),
          w_(1.0 / sigma_v, 1.0 / sigma_nh, 1.0 / sigma_nh) {}

    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        const Eigen::Quaterniond q(x[0][6], x[0][3], x[0][4], x[0][5]);
        const Mat3 R_cw = q.toRotationMatrix();
        const Eigen::Map<const Vec3> v_w(x[1]);
        const Mat3 R_base_w = R_bic_ * R_cw;
        const Vec3 v_base = R_base_w * v_w;
        const Vec3 diff = v_base - v_pred_;
        r[0] = w_.x() * diff.x();
        r[1] = w_.y() * diff.y();
        r[2] = w_.z() * diff.z();
        if (J) {
            const Mat3 WR = w_.asDiagonal() * R_base_w;
            if (J[0]) {
                Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> Jp(J[0]);
                Jp.setZero();
                Jp.block<3, 3>(0, 3) = -WR * skew(v_w);
            }
            if (J[1]) {
                Eigen::Map<Eigen::Matrix<double, 3, 9, Eigen::RowMajor>> Jv(J[1]);
                Jv.setZero();
                Jv.block<3, 3>(0, 0) = WR;
            }
        }
        return true;
    }

private:
    Mat3 R_bic_;
    Vec3 v_pred_;
    Vec3 w_;
};

// prior on a T_cw pose block (M3 step 5b, IMU-predicted pose in tracking):
//   r = [ Log(R_p^T R) / sigma_r ; (c - c_p) / sigma_p ],  c = -R^T t (camera centre)
// R <- R Exp(dtheta), t <- t + dt:  dc/ddt = -R^T,  dc/ddtheta = [c]x;  d r_rot / d dtheta = J_r^-1(e)
// ~ I + [e]x / 2. Checked numerically in test_m3.
class PosePriorCost : public ceres::SizedCostFunction<6, 7> {
public:
    PosePriorCost(const SE3 &T_cw, double sigma_r, double sigma_p)
        : Rp_(T_cw.R), cp_(T_cw.center()), wr_(1.0 / sigma_r), wp_(1.0 / sigma_p) {}
    bool Evaluate(double const *const *x, double *r, double **J) const override
    {
        Mat3 R;
        Vec3 t;
        pose_of(x[0], &R, &t);
        const Vec3 c = -R.transpose() * t;
        const Vec3 er = so3_log(Rp_.transpose() * R), ec = c - cp_;
        for (int k = 0; k < 3; k++) r[k] = wr_ * er[k], r[3 + k] = wp_ * ec[k];
        if (J && J[0]) {
            Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> M(J[0]);
            M.setZero();
            M.block<3, 3>(0, 3) = wr_ * (Mat3::Identity() + 0.5 * skew(er));  // J_r^-1 to first order
            M.block<3, 3>(3, 0) = -wp_ * R.transpose();
            M.block<3, 3>(3, 3) = wp_ * skew(c);
        }
        return true;
    }

private:
    Mat3 Rp_;
    Vec3 cp_;
    double wr_, wp_;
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
