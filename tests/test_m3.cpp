// M3 unit tests: IMU preintegration and residual (slam/imu.h).
//   synthetic: exactness against an analytic trajectory, first-order bias correction, the
//   analytic Jacobian against central differences on the state manifold;
//   EuRoC (LS_DATA, optional): preintegration from the GT state agrees with the GT
//   (results/M3/imu_check.md levels).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "ba_costs.h"
#include "dataset.h"
#include "eskf.h"
#include "imu.h"
#include "optimizer.h"
#include "vi_init.h"

static int fails = 0;
#undef CHECK  // glog (via Ceres)
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
            fails++;                                                     \
        }                                                                \
    } while (0)

using namespace ls;

namespace {

const Vec3 kG(0, 0, 9.81);
const Vec3 kBa(0.05, -0.03, 0.08), kBg(0.01, -0.008, 0.005);
const Vec3 kC(0.4, -0.3, 0.6);  // constant body rate: R(t) = R0 Exp(c t)
const Mat3 kR0 = so3_exp(Vec3(0.1, 0.2, -0.3));

// truth: R(t), p(t), v(t), a_w(t)
Mat3 R_at(double t) { return kR0 * so3_exp(kC * t); }
Vec3 p_at(double t) { return Vec3(std::sin(1.3 * t), std::cos(0.7 * t), 0.2 * t * t); }
Vec3 v_at(double t) { return Vec3(1.3 * std::cos(1.3 * t), -0.7 * std::sin(0.7 * t), 0.4 * t); }
Vec3 a_at(double t) { return Vec3(-1.69 * std::sin(1.3 * t), -0.49 * std::cos(0.7 * t), 0.4); }

std::vector<ImuSample> synth(double t0, double t1, double rate)
{
    std::vector<ImuSample> v;
    for (double t = t0; t <= t1 + 1e-12; t += 1.0 / rate) {
        ImuSample s;
        s.t = t;
        const Vec3 acc = R_at(t).transpose() * (a_at(t) + kG) + kBa, gyr = kC + kBg;
        for (int i = 0; i < 3; i++) s.acc[i] = acc[i], s.gyr[i] = gyr[i];
        v.push_back(s);
    }
    return v;
}

ImuState state_at(double t)
{
    ImuState s;
    s.R = R_at(t), s.p = p_at(t), s.v = v_at(t), s.ba = kBa, s.bg = kBg;
    return s;
}

const ImuNoise kNoise{0.02, 1e-3, 3e-3, 2e-5};

void test_exact()
{
    const auto imu = synth(0.0, 2.0, 200.0);
    for (double T : {0.05, 0.5, 1.0}) {
        ImuPreint pre;
        CHECK(preintegrate(imu, 0.3, 0.3 + T, kBa, kBg, kNoise, &pre));
        const ImuState a = state_at(0.3), b = state_at(0.3 + T);
        const double rot = so3_log(pre.dR.transpose() * a.R.transpose() * b.R).norm();
        const Vec3 dv = a.R.transpose() * (b.v - a.v + kG * T), dp = a.R.transpose() * (b.p - a.p - a.v * T + 0.5 * kG * T * T);
        std::printf("exact T=%.2f: rot %.2e rad, v %.2e, p %.2e\n", T, rot, (pre.dv - dv).norm(), (pre.dp - dp).norm());
        CHECK(std::fabs(pre.dt - T) < 1e-12);
        CHECK(rot < 1e-9);                       // constant rate: exact
        CHECK((pre.dv - dv).norm() < 2e-5 * T);  // midpoint rule on a smooth acceleration
        CHECK((pre.dp - dp).norm() < 1e-5 * T + 1e-6);
        Vec15 r;
        imu_residual(pre, a, b, kG, &r, nullptr);
        CHECK(r.norm() < 1e-2);  // whitened: far inside 1 sigma
    }
    // windows not starting on a sample: interpolated ends
    ImuPreint pre;
    CHECK(preintegrate(imu, 0.3012, 0.8037, kBa, kBg, kNoise, &pre));
    CHECK(std::fabs(pre.dt - 0.5025) < 1e-12);
    CHECK(!preintegrate(imu, 1.9, 2.5, kBa, kBg, kNoise, &pre));  // not covered
}

void test_bias_correction()
{
    const auto imu = synth(0.0, 2.0, 200.0);
    const Vec3 dba(0.02, -0.01, 0.015), dbg(0.004, 0.003, -0.002);
    ImuPreint p0, p1;
    CHECK(preintegrate(imu, 0.2, 0.7, kBa, kBg, kNoise, &p0));
    CHECK(preintegrate(imu, 0.2, 0.7, kBa + dba, kBg + dbg, kNoise, &p1));
    const Mat3 dRc = p0.dR * so3_exp(p0.J_R_bg * dbg);
    const Vec3 dvc = p0.dv + p0.J_v_ba * dba + p0.J_v_bg * dbg, dpc = p0.dp + p0.J_p_ba * dba + p0.J_p_bg * dbg;
    // first order: the remaining error is far below the change itself
    const double er = so3_log(dRc.transpose() * p1.dR).norm(), ev = (dvc - p1.dv).norm(), ep = (dpc - p1.dp).norm();
    const double cr = so3_log(p0.dR.transpose() * p1.dR).norm(), cv = (p0.dv - p1.dv).norm(), cp = (p0.dp - p1.dp).norm();
    std::printf("bias correction: rot %.1e of %.1e, v %.1e of %.1e, p %.1e of %.1e\n", er, cr, ev, cv, ep, cp);
    CHECK(er < 0.02 * cr && ev < 0.02 * cv && ep < 0.02 * cp);
}

void test_culled_imu_link()
{
    const auto full = synth(0.0, 2.0, 200);
    auto drop = full;
    drop.erase(drop.begin() + 200);
    CHECK(!imu_samples_cover(drop, 0.997, 1.002, 0.0075));  // both endpoints in the same missing-sample interval
    CHECK(imu_samples_cover(drop, 1.01, 1.05, 0.0075));     // gap lies outside the interval
    for (const char *kernel : {"ceres", "f32"}) {
        Map map;
        KeyFrame *start = map.new_keyframe(), *removed = map.new_keyframe(), *end = map.new_keyframe();
        start->t = 0.3, removed->t = 0.9, end->t = 1.6;
        for (KeyFrame *k : {start, removed, end}) {
            const auto s = state_at(k->t);
            k->T_cw = SE3(s.R, s.p).inv();
            k->has_imu = true;
            k->v = s.v, k->ba = s.ba, k->bg = s.bg;
        }
        removed->imu_link_from = start->t;
        end->imu_link_from = removed->t;
        removed->imu_break = true;
        end->compose_imu_link(*start, *removed);
        CHECK(!end->imu_link_from);
        removed->imu_break = false;
        end->imu_link_from = removed->t;
        end->compose_imu_link(*start, *removed);
        CHECK(end->imu_link_from == start->t);
        map.set_bad(removed);

        PinholeCamera cam;
        cam.fx = cam.fy = 450, cam.cx = 376, cam.cy = 240;
        Pyramid pyr;
        pyr.init(1.2, 8);
        auto f0 = std::make_shared<Features>(), f1 = std::make_shared<Features>();
        start->f = f0, end->f = f1;
        for (int i = 0; i < 18; ++i) {
            const Vec3 X((i % 3 - 1) * 0.2, (i / 3 - 2) * 0.15, 5 + (i % 4) * 0.3);
            MapPoint *mp = map.new_point(X, start);
            for (auto [k, f] : {std::make_pair(start, f0), std::make_pair(end, f1)}) {
                const Vec2 u = cam.project(k->T_cw * X);
                f->kpu.push_back(u);
                f->kps.emplace_back(u.x(), u.y(), 31);
                k->mps.push_back(nullptr);
                map.add_obs(mp, k, i);
            }
            map.update_normal_depth(mp, pyr);
        }
        BaParams p;
        p.kernel = kernel;
        ImuBa imu;
        imu.imu = &full;
        imu.chain = map.keyframes();
        imu.noise = kNoise;
        imu.cull_bridge_imu_dt = 0.0075;
        imu.last_real_imu_t = full.back().t;
        auto solve = [&] { return local_ba(map, end, cam, pyr, p, &imu); };
        CHECK(solve().n_imu == 0);  // default limit
        imu.cull_bridge_s = 2.0;
        end->imu_link_from.reset();
        CHECK(solve().n_imu == 0);  // natural long interval, not a cull bridge
        end->imu_link_from = start->t;
        end->imu_break = true;
        CHECK(solve().n_imu == 0);  // relocalization boundary even with an otherwise valid interval
        end->imu_break = false;
        imu.last_real_imu_t = 1.599;
        CHECK(solve().n_imu_cull_uncovered == 1);  // never extend a synthetic held endpoint
        imu.last_real_imu_t = full.back().t;
        imu.imu = &drop;
        const BaStats missing = solve();
        CHECK(missing.n_imu == 0 && missing.n_imu_cull_uncovered == 1);
        imu.imu = &full;
        const BaStats good = solve();
        CHECK(good.n_imu == 1 && good.n_imu_cull_bridge == 1 && !good.rejected);
        if (p.kernel == "f32") {
            imu.cull_bridge_rot_only = true;
            end->v += Vec3(0.7, -0.5, 0.3);
            end->ba += Vec3(-0.2, 0.1, 0.2);
            end->bg += Vec3(0.04, -0.02, 0.03);
            end->T_cw.R = end->T_cw.R * so3_exp(Vec3(0.005, -0.002, 0.004));
            const Vec3 v = end->v, ba = end->ba, bg = end->bg;
            imu.imu = &drop;
            const BaStats invalid = solve();
            CHECK(invalid.n_imu_cull_rot == 0 && invalid.n_imu_cull_uncovered == 1);
            imu.imu = &full;
            const BaStats rotation = solve();
            CHECK(rotation.n_imu == 0 && rotation.n_imu_cull_rot == 1 && !rotation.rejected);
            CHECK(end->v == v && end->ba == ba && end->bg == bg);
        }
    }
}

ImuState perturb(const ImuState &s, const Eigen::Matrix<double, 15, 1> &d)
{
    ImuState o = s;
    o.R = s.R * so3_exp(d.segment<3>(0));
    o.p += d.segment<3>(3);
    o.v += d.segment<3>(6);
    o.ba += d.segment<3>(9);
    o.bg += d.segment<3>(12);
    return o;
}

void test_jacobian()
{
    const auto imu = synth(0.0, 2.0, 200.0);
    ImuPreint pre;
    CHECK(preintegrate(imu, 0.4, 0.9, kBa, kBg, kNoise, &pre));
    std::mt19937 rng(3);
    std::normal_distribution<double> N(0.0, 1.0);
    double worst = 0;
    for (int trial = 0; trial < 5; trial++) {
        // states off the truth (nonzero residual, bias away from the linearization point)
        Eigen::Matrix<double, 15, 1> di, dj;
        for (int k = 0; k < 15; k++) di[k] = 0.02 * N(rng), dj[k] = 0.02 * N(rng);
        di.segment<6>(9) *= 0.2, dj.segment<6>(9) *= 0.2;
        const ImuState si = perturb(state_at(0.4), di), sj = perturb(state_at(0.9), dj);
        Vec15 r;
        Mat15x30 J;
        imu_residual(pre, si, sj, kG, &r, &J);
        const double h = 1e-6;
        for (int c = 0; c < 30; c++) {
            Eigen::Matrix<double, 15, 1> d = Eigen::Matrix<double, 15, 1>::Zero();
            d[c % 15] = h;
            Vec15 rp, rm;
            if (c < 15) {
                imu_residual(pre, perturb(si, d), sj, kG, &rp, nullptr);
                imu_residual(pre, perturb(si, -d), sj, kG, &rm, nullptr);
            } else {
                imu_residual(pre, si, perturb(sj, d), kG, &rp, nullptr);
                imu_residual(pre, si, perturb(sj, -d), kG, &rm, nullptr);
            }
            const Vec15 num = (rp - rm) / (2 * h);
            const double scale = std::max(1.0, J.col(c).norm());
            worst = std::max(worst, (num - J.col(c)).norm() / scale);
        }
    }
    std::printf("jacobian: worst relative column error %.2e\n", worst);
    CHECK(worst < 1e-4);
}

// Ceres IMU factor on camera poses (slam/ba_costs.h ImuCost): residual equals the body residual,
// zero at the truth, and the chained Jacobian matches central differences on the pose manifold.
void test_imu_cost()
{
    const auto imu = synth(0.0, 2.0, 200.0);
    ImuPreint pre;
    CHECK(preintegrate(imu, 0.4, 0.9, kBa, kBg, kNoise, &pre));
    const SE3 T_bc(so3_exp(Vec3(1.5, -0.1, 0.2)), Vec3(0.05, -0.02, 0.01));
    auto cam_pose = [&](const ImuState &s) { return (SE3(s.R, s.p) * T_bc).inv(); };
    auto blocks = [&](const ImuState &s, ba::PoseBlock *pb, double *vb) {
        pb->set(cam_pose(s));
        for (int k = 0; k < 3; k++) vb[k] = s.v[k], vb[3 + k] = s.ba[k], vb[6 + k] = s.bg[k];
    };
    ba::ImuCost cost(pre, T_bc, kG);
    ba::PoseManifold man;
    // truth: residual ~ 0
    {
        ba::PoseBlock pi, pj;
        double vi[9], vj[9];
        blocks(state_at(0.4), &pi, vi), blocks(state_at(0.9), &pj, vj);
        const double *x[4] = {pi.x, vi, pj.x, vj};
        double r[15];
        CHECK(cost.Evaluate(x, r, nullptr));
        CHECK(Eigen::Map<Vec15>(r).norm() < 1e-2);
    }
    std::mt19937 rng(5);
    std::normal_distribution<double> N(0.0, 1.0);
    double worst = 0, body_diff = 0;
    for (int trial = 0; trial < 5; trial++) {
        Eigen::Matrix<double, 15, 1> di, dj;
        for (int k = 0; k < 15; k++) di[k] = 0.02 * N(rng), dj[k] = 0.02 * N(rng);
        di.segment<6>(9) *= 0.2, dj.segment<6>(9) *= 0.2;
        const ImuState si = perturb(state_at(0.4), di), sj = perturb(state_at(0.9), dj);
        ba::PoseBlock pb[2];
        double vb[2][9];
        blocks(si, &pb[0], vb[0]), blocks(sj, &pb[1], vb[1]);
        const double *x[4] = {pb[0].x, vb[0], pb[1].x, vb[1]};
        double r[15], Jp0[15 * 7], Jv0[15 * 9], Jp1[15 * 7], Jv1[15 * 9];
        double *J[4] = {Jp0, Jv0, Jp1, Jv1};
        CHECK(cost.Evaluate(x, r, J));
        Vec15 rb;
        imu_residual(pre, si, sj, kG, &rb, nullptr);
        body_diff = std::max(body_diff, (Eigen::Map<Vec15>(r) - rb).norm());
        const double h = 1e-6;
        for (int blk = 0; blk < 4; blk++) {
            const bool pose = blk % 2 == 0;
            const int n = pose ? 6 : 9;
            for (int c = 0; c < n; c++) {
                double xp[9], xm[9];
                const double *b0 = x[blk];
                if (pose) {
                    double d[6] = {0, 0, 0, 0, 0, 0};
                    d[c] = h;
                    man.Plus(b0, d, xp);
                    d[c] = -h;
                    man.Plus(b0, d, xm);
                } else {
                    for (int k = 0; k < 9; k++) xp[k] = xm[k] = b0[k];
                    xp[c] += h, xm[c] -= h;
                }
                const double *yp[4] = {x[0], x[1], x[2], x[3]}, *ym[4] = {x[0], x[1], x[2], x[3]};
                yp[blk] = xp, ym[blk] = xm;
                double rp[15], rm[15];
                cost.Evaluate(yp, rp, nullptr);
                cost.Evaluate(ym, rm, nullptr);
                const Vec15 num = (Eigen::Map<Vec15>(rp) - Eigen::Map<Vec15>(rm)) / (2 * h);
                Vec15 an;
                for (int k = 0; k < 15; k++) an[k] = J[blk][k * (pose ? 7 : 9) + c];
                worst = std::max(worst, (num - an).norm() / std::max(1.0, an.norm()));
            }
        }
    }
    std::printf("imu cost: body residual diff %.2e, worst relative column error %.2e\n", body_diff, worst);
    CHECK(body_diff < 1e-9);
    CHECK(worst < 1e-4);
}

// Visual-inertial alignment on the analytic trajectory: the visual world is rotated, shifted and
// scaled by 1/3 against the true one; the alignment must recover scale 3, gravity, b_g, v.
void test_vi_align()
{
    const auto imu = synth(0.0, 4.0, 200.0);
    SE3 T_bc(so3_exp(Vec3(1.2, -0.4, 0.3)), Vec3(0.05, -0.02, 0.01));
    const Mat3 R_vw = so3_exp(Vec3(0.3, -0.5, 1.0));
    const Vec3 o_v(1.0, 2.0, -0.5);
    const double s_v = 1.0 / 3.0;
    std::vector<ViInitKf> kfs;
    for (double t = 0.2; t <= 3.2 + 1e-9; t += 0.25) {
        const SE3 T_wb(R_at(t), p_at(t)), T_wc = T_wb * T_bc;
        SE3 T_vc(R_vw * T_wc.R, s_v * (R_vw * T_wc.t) + o_v);
        kfs.push_back({t, T_vc.inv()});
    }
    ViInitOptions o;
    o.estimate_ba = true;
    const ViInitResult r = vi_init_align(kfs, T_bc, imu, o);
    const Vec3 Gv = R_vw * kG;
    const double gerr = std::acos(std::min(1.0, r.G.normalized().dot(Gv.normalized()))) * 180 / M_PI;
    const double verr = (r.v[3] - R_vw * v_at(kfs[3].t)).norm();
    std::printf("vi_align synthetic: status %d scale %.5f (3), g ratio %.4f, gravity err %.4f deg, bg err %.1e, ba err %.1e, v err %.1e, cond %.1e\n",
                r.status, r.scale, r.g_ratio, gerr, (r.bg - kBg).norm(), (r.ba - kBa).norm(), verr, r.cond);
    ViInitOptions o0 = o;
    o0.estimate_ba = false;
    const ViInitResult r0 = vi_init_align(kfs, T_bc, imu, o0);
    std::printf("vi_align synthetic without b_a: scale %.5f (3)\n", r0.scale);
    CHECK(r0.status == 0 && std::fabs(r0.scale - 3.0) < 0.3);  // b_a 0.05-0.08 m/s^2 left out: a few percent
    CHECK(r.status == 0);
    CHECK(std::fabs(r.scale - 3.0) < 3.0 * 0.002);
    CHECK((r.ba - kBa).norm() < 0.01);
    CHECK(gerr < 1.0);
    CHECK((r.bg - kBg).norm() < 1e-4);
    CHECK(verr < 0.05);
    CHECK((r.R_gw * r.G.normalized() - Vec3::UnitZ()).norm() < 1e-9);
    // static start: known gravity and gyro bias, b_a estimated
    ViInitOptions og = o;
    og.g_known = og.bg_known = true;
    og.G_known = Gv, og.bg0 = kBg;
    const ViInitResult rg = vi_init_align(kfs, T_bc, imu, og);
    std::printf("vi_align synthetic, gravity known: status %d scale %.5f (3), ba err %.1e\n", rg.status, rg.scale, (rg.ba - kBa).norm());
    CHECK(rg.status == 0 && std::fabs(rg.scale - 3.0) < 3.0 * 0.002 && (rg.ba - kBa).norm() < 0.01);

    // MAP vi_check on a 1.15x scale-drifted world (g=+z): recovers scale=1.15, g<0.5 deg, finite scale_sig
    std::vector<ViInitKf> kfs_chk;
    for (double t = 0.2; t <= 3.2 + 1e-9; t += 0.25) {
        const SE3 T_wb(R_at(t), p_at(t)), T_wc = T_wb * T_bc;
        SE3 T_dr(T_wc.R, T_wc.t / 1.15);
        kfs_chk.push_back({t, T_dr.inv()});
    }
    ViInitOptions oc;
    oc.check_map = true;
    oc.ba0 = kBa * 0.5;
    oc.bg0 = kBg;
    oc.map_ba_sigma = 0.15;
    oc.map_huber = 3.0;
    const ViInitResult rc = vi_init_align(kfs_chk, T_bc, imu, oc);
    const double gc_err = std::acos(std::min(1.0, rc.G.normalized().z())) * 180.0 / M_PI;
    std::printf("vi_align check_map: status %d scale %.5f (1.15), sig %.4f, g %.3f deg, ba err %.3f\n",
                rc.status, rc.scale, rc.scale_sig / std::max(1e-9, rc.scale), gc_err, (rc.ba - kBa).norm());
    CHECK(rc.status == 0 && std::fabs(rc.scale - 1.15) < 0.015 && gc_err < 0.5 && rc.scale_sig > 0.0);

    // MAP vi_check under stationary hover (zero motion): gravity stays <0.5 deg & scale_sig/scale >> 0.05 (no ba<->G blowup)
    std::vector<ImuSample> imu_still;
    const Mat3 R_st = so3_exp(Vec3(0.05, -0.04, 0.2));
    for (double t = 0.0; t <= 3.5 + 1e-9; t += 0.005) {
        ImuSample s;
        s.t = t;
        const Vec3 acc = R_st.transpose() * kG + kBa;
        for (int k = 0; k < 3; k++) s.acc[k] = acc[k], s.gyr[k] = kBg[k];
        imu_still.push_back(s);
    }
    std::vector<ViInitKf> kfs_still;
    for (double t = 0.2; t <= 3.2 + 1e-9; t += 0.25) {
        SE3 T_wc = SE3(R_st, Vec3(0.0, 0.0, 1.0)) * T_bc;
        kfs_still.push_back({t, T_wc.inv()});
    }
    const ViInitResult rs = vi_init_align(kfs_still, T_bc, imu_still, oc);
    const double gs_err = std::acos(std::min(1.0, rs.G.normalized().z())) * 180.0 / M_PI;
    std::printf("vi_align check_map hover: status %d scale %.4f, rel_sig %.3f, g %.3f deg, |ba-ba0| %.4f\n",
                rs.status, rs.scale, rs.scale_sig / std::max(1e-9, rs.scale), gs_err, (rs.ba - oc.ba0).norm());
    CHECK(rs.status == 0 && gs_err < 0.5 && (rs.scale_sig / rs.scale) > 0.1 && (rs.ba - oc.ba0).norm() < 0.1);

    // Huber MAP robustness: inject a visual position outlier on one KF and verify Huber strictly beats L2
    std::vector<ViInitKf> kfs_out = kfs;
    {
        SE3 Twc = kfs_out[5].T_cw.inv();
        Twc.t += Vec3(0.015, -0.015, 0.01);  // ~7 cm metric jump
        kfs_out[5].T_cw = Twc.inv();
    }
    ViInitOptions ol2;
    ol2.map_refine = true;
    ol2.map_huber = 0.0;
    ViInitOptions ohub = ol2;
    ohub.map_huber = 3.0;
    const ViInitResult rl2 = vi_init_align(kfs_out, T_bc, imu, ol2);
    const ViInitResult rhub = vi_init_align(kfs_out, T_bc, imu, ohub);
    std::printf("vi_align outlier: L2 scale=%.4f (err %.2f%%) vs Huber scale=%.4f (err %.2f%%)\n",
                rl2.scale, std::abs(rl2.scale - 3.0) / 3.0 * 100.0,
                rhub.scale, std::abs(rhub.scale - 3.0) / 3.0 * 100.0);
    CHECK(rhub.status == 0 && std::abs(rhub.scale - 3.0) < std::abs(rl2.scale - 3.0));
}

// EuRoC V1_01: preintegration from the GT state (GT bias) over 0.5 s windows.
void test_euroc(const std::string &data)
{
    Sequence s;
    std::string err;
    if (!s.open(data + "/euroc/V1_01_easy", Perturb{}, &err)) {
        std::fprintf(stderr, "skip EuRoC IMU test: %s\n", err.c_str());
        return;
    }
    std::vector<ImuSample> imu;
    InputFrame f;
    while (s.next(&f)) imu.insert(imu.end(), f.imu.begin(), f.imu.end());
    const auto &gt = s.gt();
    double se_r = 0, se_p = 0;
    int n = 0;
    std::vector<double> nees[3];  // whitened [theta, v, p] blocks with imu_noise_default()
    for (size_t i = 0; i + 1 < gt.size(); i += 20) {  // OpenVINS GT is 20 Hz on V1_01: windows 1 s apart
        GtPose a = gt[i], b;
        if (!s.gt_at(a.t + 0.5, &b)) continue;
        ImuPreint pre;
        if (!preintegrate(imu, a.t, b.t, Vec3(a.ba[0], a.ba[1], a.ba[2]), Vec3(a.bg[0], a.bg[1], a.bg[2]), kNoise, &pre)) continue;
        auto R = [](const GtPose &g) { return Eigen::Quaterniond(g.q[0], g.q[1], g.q[2], g.q[3]).toRotationMatrix(); };
        const Mat3 Ra = R(a), Rb = R(b);
        const Vec3 pa(a.p[0], a.p[1], a.p[2]), pb(b.p[0], b.p[1], b.p[2]), va(a.v[0], a.v[1], a.v[2]);
        const double T = pre.dt;
        {
            ImuPreint pd;
            preintegrate(imu, a.t, b.t, Vec3(a.ba[0], a.ba[1], a.ba[2]), Vec3(a.bg[0], a.bg[1], a.bg[2]), imu_noise_default(), &pd);
            ImuState si, sj;
            si.R = Ra, si.p = pa, si.v = va, si.ba = pd.ba, si.bg = pd.bg;
            sj.R = Rb, sj.p = pb, sj.v = Vec3(b.v[0], b.v[1], b.v[2]), sj.ba = pd.ba, sj.bg = pd.bg;
            // whitening by blocks: Linv is lower triangular, so use the per-block covariance
            Vec15 e;
            const Mat3 dRc = pd.dR;
            e.segment<3>(0) = so3_log(dRc.transpose() * Ra.transpose() * Rb);
            e.segment<3>(3) = Ra.transpose() * (sj.v - si.v + kG * T) - pd.dv;
            e.segment<3>(6) = Ra.transpose() * (pb - pa - va * T + 0.5 * kG * T * T) - pd.dp;
            for (int k = 0; k < 3; k++) {
                const Vec3 eb = e.segment<3>(3 * k);
                nees[k].push_back(eb.dot(pd.cov.block<3, 3>(3 * k, 3 * k).ldlt().solve(eb)));
            }
        }
        se_r += so3_log(pre.dR.transpose() * Ra.transpose() * Rb).squaredNorm();
        se_p += (Ra.transpose() * (pb - pa - va * T + 0.5 * kG * T * T) - pre.dp).squaredNorm();
        n++;
    }
    const double rr = std::sqrt(se_r / std::max(n, 1)) * 180 / M_PI, rp = std::sqrt(se_p / std::max(n, 1));
    std::printf("EuRoC V1_01 0.5 s: %d windows, rot rms %.3f deg, pos rms %.4f m (imu_check: 0.076, 0.0109)\n", n, rr, rp);
    CHECK(n > 50);
    CHECK(rr < 0.15 && rp < 0.02);
    // consistency of imu_noise_default() at 0.5 s: median NEES of chi2(3) is 2.37
    double med[3];
    for (int k = 0; k < 3; k++) {
        std::sort(nees[k].begin(), nees[k].end());
        med[k] = nees[k].empty() ? 0 : nees[k][nees[k].size() / 2];
    }
    std::printf("EuRoC V1_01 0.5 s NEES median rot / vel / pos with imu_noise_default(): %.2f / %.2f / %.2f (consistent 2.37)\n", med[0], med[1], med[2]);
    for (int k = 0; k < 3; k++) CHECK(med[k] > 0.5 && med[k] < 10.0);  // within a factor of 2 in sigma
}

}  // namespace

// PosePriorCost (M3 5b): zero at the prior, Jacobian against central differences on the manifold
void test_pose_prior()
{
    const SE3 Tp(so3_exp(Vec3(0.3, -0.2, 1.1)), Vec3(0.5, -1.0, 2.0));
    ba::PosePriorCost cost(Tp, 0.01, 0.02);
    ba::PoseManifold man;
    ba::PoseBlock pb;
    pb.set(Tp);
    double r[6];
    const double *x0[1] = {pb.x};
    using Vec6 = Eigen::Matrix<double, 6, 1>;
    CHECK(cost.Evaluate(x0, r, nullptr) && Eigen::Map<Vec6>(r).norm() < 1e-9);
    // a pose near the prior (the rotation Jacobian drops J_r^-1: exact at the prior, ~ |dtheta| off)
    const SE3 T(Tp.R * so3_exp(Vec3(0.004, -0.003, 0.002)), Tp.t + Vec3(0.01, 0.02, -0.01));
    pb.set(T);
    const double *x[1] = {pb.x};
    double J7[6 * 7];
    double *J[1] = {J7};
    CHECK(cost.Evaluate(x, r, J));
    double worst = 0;
    const double h = 1e-6;
    for (int c = 0; c < 6; c++) {
        double d[6] = {0, 0, 0, 0, 0, 0}, xp[7], xm[7], rp[6], rm[6];
        d[c] = h;
        man.Plus(pb.x, d, xp);
        d[c] = -h;
        man.Plus(pb.x, d, xm);
        const double *a[1] = {xp}, *b[1] = {xm};
        cost.Evaluate(a, rp, nullptr), cost.Evaluate(b, rm, nullptr);
        for (int k = 0; k < 6; k++) {
            const double e = std::abs((rp[k] - rm[k]) / (2 * h) - J7[k * 7 + c]) / (1.0 + std::abs(J7[k * 7 + c]));
            if (e > 1e-2) std::printf("  prior J r%d c%d num %.4f ana %.4f\n", k, c, (rp[k] - rm[k]) / (2 * h), J7[k * 7 + c]);
            worst = std::max(worst, e);
        }
    }
    std::printf("pose prior Jacobian worst relative error %.2e\n", worst);
    CHECK(worst < 1e-2);
}

void test_eskf()
{
    const ImuNoise noise = imu_noise_default();
    EskfParams ep;
    ep.wheel_sigma_v = 0.08;
    ep.wheel_sigma_nh = 0.08;
    ep.slip_w = 0.30;
    ep.chi2_wheel = 12.84;

    // 1. Exact propagation on circular planar motion (v_x = 0.8 m/s, w_z = 0.4 rad/s)
    const double vx = 0.8, wz = 0.4, dt = 0.005;  // 200 Hz
    const int N = 400;                            // 2.0 s
    const Vec3 ba_true(0.35, -0.25, 0.10);
    const Vec3 bg_true(0.002, -0.003, 0.005);
    const SE3 T_bi(Mat3::Identity(), Vec3(0.15, -0.05, 0.0));

    std::vector<ImuSample> imu;
    std::deque<OdomSample> odom;
    imu.reserve(N + 1);
    for (int k = 0; k <= N; k++) {
        const double tk = k * dt;
        const Vec3 a_b(0.0, wz * vx, 9.81);
        const Vec3 g_b(0.0, 0.0, wz);
        ImuSample s;
        s.t = tk;
        const Vec3 am = a_b + ba_true;
        const Vec3 gm = g_b + bg_true;
        for (int c = 0; c < 3; c++) s.acc[c] = am[c], s.gyr[c] = gm[c];
        imu.push_back(s);
        if (k % 4 == 0) {  // 50 Hz wheel odometry (at base_link)
            // v_imu = v_base - w x t_bi => v_base_x = vx + wz * t_bi.y() ... check imu.h:
            // imu.h: v_base = (vx_odom - wz*t_bi.y, wz*t_bi.x, 0) = T_bi.R * v_imu_body
            // Here we set exact IMU-point body velocity v_imu = (vx, 0, 0), so:
            // vx_odom = vx + wz * t_bi.y(); wait: to match v_imu = T_bi.R^T * (vx_o - wz*ty, wz*tx, 0),
            // let base_link move with planar twist (vx, wz) so v_imu = (vx - wz*ty, wz*tx, 0).
            OdomSample os;
            os.t = tk;
            os.vx = vx;
            os.wz = wz;
            odom.push_back(os);
        }
    }

    // Recompute exact IMU samples for a rigid body whose base_link has constant planar twist (vx, wz)
    // and IMU sits at T_bi.t in base_link frame:
    //   p_imu_w(t) = p_base_w(t) + R(t) * (-T_bi.t)  [since T_bi maps imu -> base: p_base = R_bi p_imu + t_bi => p_imu_in_base = -R_bi^T t_bi]
    //Wait: check imu.h:133: v_base = (wscale * vx - wz * T_bi.t.y(), wz * T_bi.t.x(), 0.0).
    // That corresponds to r_imu_in_base = (+T_bi.t.x, +T_bi.t.y, 0), since w x r = (-wz*ry, wz*rx, 0).
    // So v_imu_body = (vx - wz*t_bi.y, wz*t_bi.x, 0) (constant in body frame!),
    // and a_imu_body = w x v_imu_body = (-wz * v_imu_y, +wz * v_imu_x, 0) = (-wz^2 * tx, wz * (vx - wz * ty), 0).
    const Vec3 v_imu_body(vx - wz * T_bi.t.y(), wz * T_bi.t.x(), 0.0);
    const Vec3 a_cent(-wz * v_imu_body.y(), wz * v_imu_body.x(), 9.81);
    for (int k = 0; k <= N; k++) {
        const Vec3 am = a_cent + ba_true;
        const Vec3 gm = Vec3(0.0, 0.0, wz) + bg_true;
        for (int c = 0; c < 3; c++) imu[k].acc[c] = am[c], imu[k].gyr[c] = gm[c];
    }
    const double T_end = N * dt;
    const Mat3 R_end = so3_exp(Vec3(0, 0, wz * T_end));
    // Exact p(T) = int_0^T R(t) v_imu_body dt
    const Vec3 p_end((v_imu_body.x() * std::sin(wz * T_end) + v_imu_body.y() * (std::cos(wz * T_end) - 1.0)) / wz,
                     (v_imu_body.x() * (1.0 - std::cos(wz * T_end)) + v_imu_body.y() * std::sin(wz * T_end)) / wz, 0.0);
    const Vec3 v_end = R_end * v_imu_body;

    // 1a. Exact biases: IMU-only ESKF propagation matches analytic trajectory
    Eskf f_exact;
    f_exact.init(0.0, SE3(), v_imu_body, ba_true, bg_true, ep);
    CHECK(f_exact.propagate_to(T_end, imu, noise, ep, nullptr, false));
    const double err_p_exact = (f_exact.p - p_end).norm();
    const double err_r_exact = so3_log(R_end.transpose() * f_exact.R).norm();
    std::printf("eskf exact prop: dp %.2e m, dr %.2e rad\n", err_p_exact, err_r_exact);
    CHECK(err_p_exact < 1e-3 && err_r_exact < 1e-5);

    // 2. Biased accel (ba0 = 0 vs ba_true ~ 0.44 m/s^2): wheel+NHC dramatically suppresses blind coast drift
    Eskf f_imu, f_wh;
    f_imu.init(0.0, SE3(), v_imu_body, Vec3::Zero(), bg_true, ep);
    f_wh.init(0.0, SE3(), v_imu_body, Vec3::Zero(), bg_true, ep);
    CHECK(f_imu.propagate_to(T_end, imu, noise, ep, nullptr, false));
    CHECK(f_wh.propagate_to(T_end, imu, noise, ep, &odom, true, T_bi, 1.0));
    const double dp_imu = (f_imu.p - p_end).norm();
    const double dp_wh = (f_wh.p - p_end).norm();
    const double dv_imu = (f_imu.v - v_end).norm();
    const double dv_wh = (f_wh.v - v_end).norm();
    std::printf("eskf biased coast 2s: imu dp=%.3f m dv=%.3f m/s | wheel dp=%.3f m dv=%.3f m/s (ok=%d rej=%d)\n",
                dp_imu, dv_imu, dp_wh, dv_wh, f_wh.n_wheel_ok, f_wh.n_wheel_rej);
    CHECK(dp_imu > 0.5 && dp_wh < 0.15 * dp_imu && dv_wh < 0.25 * dv_imu && f_wh.n_wheel_ok >= 90 && f_wh.n_wheel_rej == 0);
    // Covariance must remain symmetric positive definite
    CHECK((f_wh.P - f_wh.P.transpose()).norm() < 1e-10);
    CHECK(Eigen::LLT<Mat15>(f_wh.P).info() == Eigen::Success);

    // 3. Wheel slip rejection: yaw mismatch and sudden velocity spike rejected by slip / chi2 gate
    const int rej_before = f_wh.n_wheel_rej;
    CHECK(!f_wh.update_wheel(vx, wz + 0.8, Vec3(0, 0, wz) + bg_true, T_bi, 1.0, ep));  // yaw slip
    CHECK(!f_wh.update_wheel(vx + 5.0, wz, Vec3(0, 0, wz) + bg_true, T_bi, 1.0, ep));  // mahalanobis spike
    CHECK(f_wh.n_wheel_rej == rej_before + 2);

    // 4. Visual pose update pulls drifted state back and shrinks position covariance; ZUPT damps velocity
    const double sig_p_before = f_imu.sigma_p_rms();
    CHECK(f_imu.update_pose(SE3(R_end, p_end), 0.01, 0.02, 0.0));
    CHECK((f_imu.p - p_end).norm() < 0.05 && f_imu.sigma_p_rms() < sig_p_before);
    CHECK(Eigen::LLT<Mat15>(f_imu.P).info() == Eigen::Success);
    Eskf f_still;
    f_still.init(0.0, SE3(), Vec3(0.1, -0.05, 0.02), Vec3::Zero(), Vec3::Zero(), ep);
    CHECK(f_still.update_zupt(ep));
    CHECK(f_still.v.norm() < 0.03);
}

int main()
{
    test_exact();
    test_culled_imu_link();
    test_bias_correction();
    test_jacobian();
    test_vi_align();
    test_imu_cost();
    test_pose_prior();
    test_eskf();
    if (const char *d = std::getenv("LS_DATA")) test_euroc(d);
    else std::fprintf(stderr, "LS_DATA not set: EuRoC IMU test skipped\n");
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
