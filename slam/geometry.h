// Rigid transforms and small geometry helpers (double, Eigen).
//
// Pose convention: T_cw maps world points into the camera (X_c = R X_w + t).
#ifndef LIGHT_SLAM_GEOMETRY_H
#define LIGHT_SLAM_GEOMETRY_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/SVD>

namespace ls {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;

struct SE3 {
    Mat3 R = Mat3::Identity();
    Vec3 t = Vec3::Zero();

    SE3() = default;
    SE3(const Mat3 &R_, const Vec3 &t_) : R(R_), t(t_) {}
    static SE3 from_qt(const Eigen::Quaterniond &q, const Vec3 &t) { return SE3(q.normalized().toRotationMatrix(), t); }
    static SE3 from_rowmajor(const double *T)
    {
        SE3 s;
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) s.R(r, c) = T[4 * r + c];
            s.t[r] = T[4 * r + 3];
        }
        return s;
    }
    Eigen::Quaterniond q() const { return Eigen::Quaterniond(R).normalized(); }
    SE3 inv() const { return SE3(R.transpose(), -R.transpose() * t); }
    SE3 operator*(const SE3 &o) const { return SE3(R * o.R, R * o.t + t); }
    Vec3 operator*(const Vec3 &x) const { return R * x + t; }
    Vec3 center() const { return -R.transpose() * t; }  // camera centre in world for T_cw
    // projects R onto SO(3) (dev_plan 1.2: re-orthonormalize after updates)
    void orthonormalize()
    {
        Eigen::JacobiSVD<Mat3> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Mat3 U = svd.matrixU(), V = svd.matrixV();
        R = U * V.transpose();
        if (R.determinant() < 0) {
            U.col(2) *= -1;
            R = U * V.transpose();
        }
    }
};

inline Mat3 skew(const Vec3 &v)
{
    Mat3 m;
    m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return m;
}

// Linear (DLT) triangulation from two normalized image points and T_cw poses. Returns false
// for a degenerate configuration.
inline bool triangulate(const Vec2 &x1, const SE3 &T1, const Vec2 &x2, const SE3 &T2, Vec3 *X)
{
    Eigen::Matrix<double, 4, 4> A;
    Eigen::Matrix<double, 3, 4> P1, P2;
    P1 << T1.R, T1.t;
    P2 << T2.R, T2.t;
    A.row(0) = x1.x() * P1.row(2) - P1.row(0);
    A.row(1) = x1.y() * P1.row(2) - P1.row(1);
    A.row(2) = x2.x() * P2.row(2) - P2.row(0);
    A.row(3) = x2.y() * P2.row(2) - P2.row(1);
    Eigen::JacobiSVD<Eigen::Matrix4d> svd(A, Eigen::ComputeFullV);
    const Eigen::Vector4d h = svd.matrixV().col(3);
    if (std::abs(h[3]) < 1e-12) return false;
    *X = h.head<3>() / h[3];
    return X->allFinite();
}

}  // namespace ls
#endif
