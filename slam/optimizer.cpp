#include "optimizer.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <unordered_set>

#include <ceres/ceres.h>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include "ba_costs.h"
#include "kernel/ba_kernel.h"
#include "kernel/gba_kernel.h"
#include "kernel/real.h"

namespace ls {

KernelStats &kernel_stats()
{
    static KernelStats s;
    return s;
}

namespace {
using namespace ba;

int g_pose_kernel = 0;  // 0 ceres, 1 f64, 2 f32, 3 f32 counted
bool g_stereo = false;  // stereo.ba
double g_stereo_ba_max_z = 0.0;  // stereo.ba_max_depth_b * baseline (0 = no cutoff)
double g_stereo_ba_weight_z = 0.0;  // stereo.ba_weight_depth_b * baseline (0 = uniform)
int g_kb4_radial_weight = 0;        // ba.kb4_radial_weight (0=off, 1=BA, 2=BA+pose)
SE3 g_T_rl;

double depth_inv_s(const PinholeCamera &cam, const Features &f, int i, double pyramid_scale)
{
    const double z = f.depth[i];
    const double sigma_px = cam.fx * std::abs(g_T_rl.t.x()) * f.depth_sigma[i] / (z * z);
    return 1.0 / std::max(sigma_px, pyramid_scale);
}

bool has_hw_right(const Features &f, int i)
{
    return g_stereo && !f.depth_sigma.empty() && f.has_depth(i);
}

// The BA kernel packs the scale index into six bits. Keep exact weights when
// they fit and otherwise give the host observations a shared logarithmic table.
void fit_depth_weights(std::vector<kern::KObs> *obs)
{
    constexpr size_t bins = 64;
    std::unordered_set<double> unique;
    for (const auto &o : *obs) {
        unique.insert(o.inv_s);
        if (unique.size() > bins) break;
    }
    if (unique.size() <= bins) return;
    const auto limits = std::minmax_element(obs->begin(), obs->end(),
                                            [](const auto &a, const auto &b) { return a.inv_s < b.inv_s; });
    const double lo = std::log(limits.first->inv_s);
    const double step = (std::log(limits.second->inv_s) - lo) / (bins - 1);
    if (step <= 0) return;
    std::array<double, bins> weights;
    for (size_t i = 0; i < bins; i++) weights[i] = std::exp(lo + i * step);
    for (auto &o : *obs) {
        const auto bin = std::clamp(std::lround((std::log(o.inv_s) - lo) / step), 0L, (long)bins - 1);
        o.inv_s = weights[bin];
    }
}

int kernel_code(const std::string &k)
{
    if (k == "f64") return 1;
    if (k == "f32") return 2;
    if (k == "f32c") return 3;
    return 0;
}

kern::KResult kern_ba(int code, kern::KProblem &P, const kern::KOptions &o)
{
    if (code == 1) return kern::ba_solve<double>(P, o);
    if (code == 3) return kern::ba_solve<kern::cfloat>(P, o);
    return kern::ba_solve<float>(P, o);
}

kern::KResult kern_pose(int code, kern::KPoseProblem &P, const kern::KOptions &o)
{
    if (code == 1) return kern::pose_solve<double>(P, o);
    if (code == 3) return kern::pose_solve<kern::cfloat>(P, o);
    return kern::pose_solve<float>(P, o);
}

void put_cam(const SE3 &T, kern::KCam *c)
{
    for (int r = 0; r < 3; r++) {
        for (int k = 0; k < 3; k++) c->R[3 * r + k] = T.R(r, k);
        c->t[r] = T.t[r];
    }
}

SE3 get_cam(const kern::KCam &c)
{
    SE3 T;
    for (int r = 0; r < 3; r++) {
        for (int k = 0; k < 3; k++) T.R(r, k) = c.R[3 * r + k];
        T.t[r] = c.t[r];
    }
    T.orthonormalize();
    return T;
}

void put_mat(const Mat3 &M, double *d)
{
    for (int r = 0; r < 3; r++)
        for (int k = 0; k < 3; k++) d[3 * r + k] = M(r, k);
}

double visual_chi2(const PinholeCamera &cam, const Vec2 &u, const Vec3 &Xc, double inv_s)
{
    Proj proj(u, inv_s, cam);
    double r[2];
    proj.eval(Xc, r, nullptr);
    return r[0] * r[0] + r[1] * r[1];
}

// Experimental scalar outer-FoV down-weighting for spherical KB4 residuals (ba.kb4_radial_weight).
// Limitations: (1) applies r to both tangent axes instead of the anisotropic (r, t) radial/tangential
// Jacobian, so it under-weights the tangential axis (where raw-pixel noise maps to std 1/t < 1);
// (2) quantized to 0.1 bins to fit ba_kernel's 64-entry os_lut; (3) must NOT be applied inside
// visual_chi2 / right_chi2 outlier gates or outlier rejection gets relaxed; (4) OpenLORIS Mono s0
// showed home1-3 sensitivity (mode 1: scale 1.204 / ATE6_SE3 41.6 cm; mode 2 & mode 1+out22: rst 0->1).
double kb4_radial_weight(const PinholeCamera &cam, const Vec2 &u)
{
    if (!cam.spherical_residual()) return 1.0;
    const Vec2 m = cam.normalize(u);
    const double theta = std::atan(m.norm());
    const double r = std::clamp(cam.kb4_radial(theta), 0.3, 1.0);
    // Quantize to 0.1 steps (<= 8 bins) so ba_kernel's 64-entry os_lut never overflows.
    return std::round(r * 10.0) * 0.1;
}

double free_ba_std(const std::vector<KeyFrame *> &free_kfs)
{
    if (free_kfs.size() < 2) return 1e9;
    Vec3 mean = Vec3::Zero();
    for (const KeyFrame *k : free_kfs) mean += k->ba;
    mean /= (double)free_kfs.size();
    Vec3 variance = Vec3::Zero();
    for (const KeyFrame *k : free_kfs) {
        const Vec3 d = k->ba - mean;
        variance += d.cwiseProduct(d);
    }
    variance /= (double)free_kfs.size();
    return variance.cwiseSqrt().norm();
}

ceres::Solver::Options solver_options(int iters, bool schur)
{
    ceres::Solver::Options o;
    o.linear_solver_type = schur ? ceres::DENSE_SCHUR : ceres::DENSE_QR;  // <= ~40 keyframes: dense reduced system
    o.max_num_iterations = iters;
    o.num_threads = 1;
    o.minimizer_progress_to_stdout = false;
    o.logging_type = ceres::SILENT;
    return o;
}

struct ObsRef {
    ceres::ResidualBlockId id;
    MapPoint *p;
    KeyFrame *k;
    int idx;
    bool right = false;
};

bool ba_preintegrate(const ImuBa &imu, const KeyFrame &ki, const KeyFrame &kj, BaStats &st, ImuPreint *pre)
{
    const double dt = kj.t - ki.t;
    const bool long_link = dt > imu.max_dt;
    const bool cull_bridge = long_link && dt <= imu.cull_bridge_s &&
                             ki.lineage == kj.lineage && kj.imu_link_from == ki.t;
    if (long_link) {
        // The BA buffer can end in a synthetic held sample; a cull bridge cannot use it.
        if (!cull_bridge || kj.t > imu.last_real_imu_t ||
            !imu_samples_cover(*imu.imu, ki.t, kj.t, imu.cull_bridge_imu_dt)) {
            ++st.n_imu_gap;
            if (cull_bridge) ++st.n_imu_cull_uncovered;
            return false;
        }
    }
    ImuNoise noise = imu.noise;
    if (imu.acc_dt_k > 0.0 && dt > 0.0) noise.acc_n *= 1.0 + imu.acc_dt_k * dt;
    if (imu.acc_gap_k > 0.0 && kj.imu_after_gap) noise.acc_n *= 1.0 + imu.acc_gap_k;
    if (!preintegrate(*imu.imu, ki.t, kj.t, ki.ba, ki.bg, noise, pre)) {
        if (long_link) ++st.n_imu_gap;
        return false;
    }
    if (cull_bridge) ++st.n_imu_cull_bridge;
    return true;
}

BaStats run_ba_kern(Map &map, const std::vector<KeyFrame *> &free_kfs, const std::vector<KeyFrame *> &fixed_kfs,
                    const std::vector<MapPoint *> &pts, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p, int iters1,
                    int iters2, const ImuBa *imu, const IdMap<KeyFrame, char> *imu_scope);

// the BA core shared by local and global BA
BaStats run_ba(Map &map, const std::vector<KeyFrame *> &free_kfs, const std::vector<KeyFrame *> &fixed_kfs,
               const std::vector<MapPoint *> &pts, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p, int iters1,
               int iters2, const ImuBa *imu = nullptr, const IdMap<KeyFrame, char> *imu_scope = nullptr)
{
    if (kernel_code(p.kernel) != 0) return run_ba_kern(map, free_kfs, fixed_kfs, pts, cam, pyr, p, iters1, iters2, imu, imu_scope);
    if (imu && imu->cull_bridge_rot_only) throw std::invalid_argument("rotation-only cull bridges require the own BA kernel");
    BaStats st;
    st.n_free = (int)free_kfs.size(), st.n_fixed = (int)fixed_kfs.size();
    IdMap<KeyFrame, std::unique_ptr<PoseBlock>> poses;
    IdMap<KeyFrame, bool> is_free;
    for (auto *k : free_kfs) poses[k].reset(new PoseBlock), poses[k]->set(k->T_cw), is_free[k] = true;
    for (auto *k : fixed_kfs) poses[k].reset(new PoseBlock), poses[k]->set(k->T_cw), is_free[k] = false;

    ceres::Problem::Options po;
    po.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    po.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    ceres::Problem prob(po);
    PoseManifold pman;
    ceres::LossFunction *loss = new ceres::HuberLoss(std::sqrt(p.huber2));  // shared by all residuals, freed here
    for (auto &kv : poses) prob.AddParameterBlock(kv.second->x, 7, &pman);

    const bool inv = p.point == "invdepth";
    std::vector<std::array<double, 3>> X(pts.size());
    std::vector<double> rho(pts.size(), 0.0);
    std::vector<KeyFrame *> host(pts.size(), nullptr);
    std::vector<char> used(pts.size(), 0);  // point has residuals in this problem
    std::vector<Vec3> bearing(pts.size());
    std::vector<ObsRef> obs;
    std::vector<std::pair<MapPoint *, KeyFrame *>> pre_out;
    for (size_t i = 0; i < pts.size(); i++) {
        MapPoint *mp = pts[i];
        if (!mp->X.allFinite() || mp->bearing_only) continue;  // never feed a broken or bearing-only point to BA
        const auto so = mp->sorted_obs();
        if (inv) {
            if (p.inv_host_fix) {
                const double th2 = p.outlier_px * p.outlier_px;
                int best_oct = 99;
                double best_chi2 = 1e18;
                for (auto &o : so) {
                    if (!is_free.count(o.first) || !is_free[o.first]) continue;
                    const Vec3 Xh_c = o.first->T_cw * mp->X;
                    if (Xh_c.z() <= 1e-3) continue;
                    const int oc = o.first->f->kps[o.second].octave;
                    const double c2 = visual_chi2(cam, o.first->f->kpu[o.second], Xh_c, 1.0 / pyr.s[oc]);
                    if (c2 > th2) continue;
                    const bool clean = c2 <= 4.0;
                    const int eff_oct = clean ? oc : (oc + 32);
                    if (eff_oct < best_oct || (eff_oct == best_oct && c2 < best_chi2)) {
                        best_oct = eff_oct;
                        best_chi2 = c2;
                        host[i] = o.first;
                    }
                }
            } else {
                int best_oct = 99;
                for (auto &o : so) {
                    if (!is_free.count(o.first) || !is_free[o.first]) continue;
                    const int oc = o.first->f->kps[o.second].octave;
                    if (oc < best_oct) best_oct = oc, host[i] = o.first;
                }
            }
            if (!host[i]) continue;
            const Vec3 Xh = host[i]->T_cw * mp->X;
            if (Xh.z() <= 1e-6) {
                host[i] = nullptr;  // not parameterized: skipped (and not written back)
                continue;
            }
            const Vec2 n = cam.normalize(host[i]->f->kpu[mp->obs.at(host[i])]);
            bearing[i] = Vec3(n.x(), n.y(), 1.0);
            rho[i] = 1.0 / Xh.z();
        } else {
            X[i] = {mp->X.x(), mp->X.y(), mp->X.z()};
        }
        int n_res = 0;
        // the point as this parameterization starts it (invdepth: on the host ray)
        const Vec3 X0 = inv ? Vec3(host[i]->T_cw.inv() * Vec3(bearing[i] / rho[i])) : mp->X;
        for (auto &o : so) {
            auto it = poses.find(o.first);
            if (it == poses.end()) continue;
            const bool host_obs = inv && o.first == host[i];
            const bool hw_right = has_hw_right(*o.first->f, o.second);
            if (host_obs && !hw_right) continue;
            // a view with the start point behind it would make the initial cost not evaluable:
            // that observation is dropped as an outlier up front
            if ((o.first->T_cw * X0).z() < 1e-6) {
                pre_out.push_back({mp, o.first});
                continue;
            }
            const int oc = o.first->f->kps[o.second].octave;
            const Vec2 &u = o.first->f->kpu[o.second];
            const double rw = p.kb4_radial_weight > 0 ? kb4_radial_weight(cam, u) : 1.0;
            PoseBlock *pb = it->second.get();
            ceres::ResidualBlockId id;
            if (!host_obs) {
                if (inv) {
                    PoseBlock *hb = poses[host[i]].get();
                    id = prob.AddResidualBlock(new ReprojInvDepth(Proj(u, rw / pyr.s[oc], cam), bearing[i]), loss, hb->x, pb->x, &rho[i]);
                } else {
                    id = prob.AddResidualBlock(new ReprojXYZ(Proj(u, rw / pyr.s[oc], cam)), loss, pb->x, X[i].data());
                }
                obs.push_back({id, mp, o.first, o.second});
                n_res++;
            }
            if (hw_right) {
                const Features &f = *o.first->f;
                const Proj proj(f.kpr[o.second], depth_inv_s(cam, f, o.second, pyr.s[oc]), cam, g_T_rl.t.x());
                if (host_obs)
                    id = prob.AddResidualBlock(new ReprojHostDepth(proj, bearing[i]), loss, &rho[i]);
                else if (inv)
                    id = prob.AddResidualBlock(new ReprojInvDepth(proj, bearing[i]), loss, poses[host[i]]->x, pb->x, &rho[i]);
                else
                    id = prob.AddResidualBlock(new ReprojXYZ(proj), loss, pb->x, X[i].data());
                obs.push_back({id, mp, o.first, o.second, true});
                n_res++;
            }
        }
        if (n_res == 0) {
            if (inv) host[i] = nullptr;
            continue;
        }
        if (inv) prob.SetParameterLowerBound(&rho[i], 0, 1e-6);
        used[i] = 1;
        st.n_points++;
    }
    st.n_obs = (int)obs.size();
    // IMU factors: free keyframe <- time predecessor
    IdMap<KeyFrame, std::array<double, 9>> vbs;
    if (imu && imu->imu && !imu->imu->empty()) {
        IdMap<KeyFrame, KeyFrame *> pred;
        for (size_t i = 1; i < imu->chain.size(); i++) pred[imu->chain[i]] = imu->chain[i - 1];
        auto vb_of = [&](KeyFrame *k, bool fixed) -> double * {
            auto it = vbs.find(k);
            if (it != vbs.end()) return it->second.data();
            std::array<double, 9> a;
            for (int c = 0; c < 3; c++) a[c] = k->v[c], a[3 + c] = k->ba[c], a[6 + c] = k->bg[c];
            double *d = (vbs[k] = a).data();
            prob.AddParameterBlock(d, 9);
            if (fixed) prob.SetParameterBlockConstant(d);
            return d;
        };
        for (KeyFrame *kj : free_kfs) {
            if (imu_scope && !imu_scope->count(kj)) continue;
            auto pi = pred.find(kj);
            if (!kj->has_imu || kj->imu_break || pi == pred.end()) continue;
            KeyFrame *ki = pi->second;
            if (!ki->has_imu) continue;
            ImuPreint pre;
            if (!ba_preintegrate(*imu, *ki, *kj, st, &pre)) continue;
            if (!poses.count(ki)) {  // predecessor outside the window: fixed
                poses[ki].reset(new PoseBlock), poses[ki]->set(ki->T_cw), is_free[ki] = false;
                prob.AddParameterBlock(poses[ki]->x, 7, &pman);
            }
            const bool fi = !is_free[ki] || (imu_scope && !imu_scope->count(ki));
            double *vi = vb_of(ki, fi), *vj = vb_of(kj, false);
            ceres::LossFunction *iloss = imu->imu_huber > 0.0 ? new ceres::HuberLoss(imu->imu_huber) : nullptr;
            prob.AddResidualBlock(new ImuCost(pre, imu->T_bc, imu->G), iloss, poses[ki]->x, vi, poses[kj]->x, vj);
            st.n_imu++;
        }
        if (imu->zupt_sigma > 0)
            for (KeyFrame *k : free_kfs)
                if (k->still && vbs.count(k)) {
                    ceres::LossFunction *zloss = imu->zupt_huber > 0 ? new ceres::HuberLoss(imu->zupt_huber) : nullptr;
                    prob.AddResidualBlock(new ZeroVelCost(imu->zupt_sigma), zloss, vbs[k].data());
                }
        if (imu->use_wheel)
            for (KeyFrame *k : free_kfs)
                if (k->has_wheel && vbs.count(k) && poses.count(k)) {
                    ceres::LossFunction *wloss = imu->wheel_huber > 0 ? new ceres::HuberLoss(imu->wheel_huber) : nullptr;
                    prob.AddResidualBlock(new WheelVelCost(imu->T_bi, imu->T_bc.R, imu->wheel_scale * k->wheel_vx, k->wheel_wz,
                                                           imu->wheel_sigma_v, imu->wheel_sigma_nh),
                                          wloss, poses[k]->x, vbs[k].data());
                }
    }
    // gauge
    bool any_fixed = false;
    for (auto &kv : poses)
        if (!is_free[kv.first]) {
            prob.SetParameterBlockConstant(kv.second->x);
            any_fixed = true;
        }
    if (!any_fixed && !free_kfs.empty()) {
        KeyFrame *k0 = *std::min_element(free_kfs.begin(), free_kfs.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
        prob.SetParameterBlockConstant(poses[k0]->x);
    }
    if (obs.empty()) {
        delete loss;
        return st;
    }

    auto point_of = [&](size_t i) -> Vec3 {
        if (inv) {
            const SE3 Th = poses[host[i]]->get();
            return Th.inv() * Vec3(bearing[i] / rho[i]);
        }
        return Vec3(X[i][0], X[i][1], X[i][2]);
    };
    IdMap<MapPoint, size_t> pidx;
    for (size_t i = 0; i < pts.size(); i++) pidx[pts[i]] = i;
    auto is_outlier = [&](const ObsRef &o) {
        const SE3 T = poses[o.k]->get();
        const Vec3 Xc = T * point_of(pidx[o.p]);
        if (Xc.z() <= 0) return true;
        const int oc = o.k->f->kps[o.idx].octave;
        if (o.right) {
            const Features &f = *o.k->f;
            return visual_chi2(cam, f.kpr[o.idx], g_T_rl * Xc, depth_inv_s(cam, f, o.idx, pyr.s[oc])) >
                   p.outlier_px * p.outlier_px;
        }
        return visual_chi2(cam, o.k->f->kpu[o.idx], Xc, 1.0 / pyr.s[oc]) > p.outlier_px * p.outlier_px;
    };

    ceres::Solver::Summary sum;
    ceres::Solve(solver_options(iters1, true), &prob, &sum);
    st.cost0 = sum.initial_cost;
    if (std::getenv("LS_BA_DEBUG"))
        std::fprintf(stderr, "ba pass1: %s | eval res %.1f jac %.1f lin %.1f total %.1f ms\n", sum.BriefReport().c_str(),
                     1e3 * sum.residual_evaluation_time_in_seconds, 1e3 * sum.jacobian_evaluation_time_in_seconds,
                     1e3 * sum.linear_solver_time_in_seconds, 1e3 * sum.total_time_in_seconds);
    std::vector<char> out(obs.size(), 0);
    for (size_t j = 0; j < obs.size(); j++)
        if (is_outlier(obs[j])) {
            out[j] = 1;
            prob.RemoveResidualBlock(obs[j].id);
        }
    if (prob.NumResidualBlocks() > 0) {
        ceres::Solve(solver_options(iters2, true), &prob, &sum);
    }
    st.cost1 = sum.final_cost;
    // divergence guard: nothing is written back if the solution looks broken
    {
        const bool finite = std::isfinite(st.cost0) && std::isfinite(st.cost1);
        if (!finite || !sum.IsSolutionUsable()) {
            char b[200];
            std::snprintf(b, sizeof b, "cost not finite / unusable (cost0 %g cost1 %g, %s)", st.cost0, st.cost1, sum.message.c_str());
            st.reject_reason = b;
        }
        for (auto *k : free_kfs) {
            if (!st.reject_reason.empty()) break;
            const SE3 Tn = poses[k]->get();
            const double depth = std::max(1e-6, k->median_depth());
            const double move = (Tn.center() - k->T_cw.center()).norm();
            const double rot = Eigen::AngleAxisd(Tn.R * k->T_cw.R.transpose()).angle() * 180.0 / M_PI;
            if (!Tn.t.allFinite() || move > p.guard_move * depth || rot > p.guard_rot_deg) {
                char b[160];
                std::snprintf(b, sizeof b, "keyframe %ld moved %.3f (depth %.3f) rotated %.1f deg", k->id, move, depth, rot);
                st.reject_reason = b;
            }
        }
        if (!st.reject_reason.empty()) {
            st.rejected = true;
            delete loss;
            return st;
        }
    }
    // scale change of this BA: length of the id-ordered chain of all keyframes (free and fixed)
    {
        std::vector<KeyFrame *> all(free_kfs);
        all.insert(all.end(), fixed_kfs.begin(), fixed_kfs.end());
        std::sort(all.begin(), all.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
        double l0 = 0, l1 = 0;
        for (size_t i = 1; i < all.size(); i++) {
            l0 += (all[i]->T_cw.center() - all[i - 1]->T_cw.center()).norm();
            l1 += (poses[all[i]]->get().center() - poses[all[i - 1]]->get().center()).norm();
        }
        st.scale_ratio = l0 > 0 ? l1 / l0 : 1.0;
    }
    // final classification (also catches new outliers after pass 2) and write-back
    for (auto &kv : poses)
        if (is_free[kv.first]) kv.first->T_cw = kv.second->get();
    for (auto &kv : vbs)
        if (is_free[kv.first] && (!imu_scope || imu_scope->count(kv.first))) {
            const auto &d = kv.second;
            if (!std::all_of(d.begin(), d.end(), [](double v) { return std::isfinite(v); })) continue;
            kv.first->v = Vec3(d[0], d[1], d[2]), kv.first->ba = Vec3(d[3], d[4], d[5]), kv.first->bg = Vec3(d[6], d[7], d[8]);
        }
    st.ba_std = free_ba_std(free_kfs);
    for (size_t i = 0; i < pts.size(); i++) {
        if (!used[i]) continue;
        const Vec3 Xn = point_of(i);
        if (Xn.allFinite()) pts[i]->X = Xn;
    }
    for (size_t j = 0; j < obs.size(); j++) {
        if (obs[j].right) continue;  // Keep the left observation when only depth disagrees.
        if (!out[j]) {
            const Vec3 Xc = obs[j].k->T_cw * obs[j].p->X;
            const int oc = obs[j].k->f->kps[obs[j].idx].octave;
            out[j] = Xc.z() <= 0 ||
                     visual_chi2(cam, obs[j].k->f->kpu[obs[j].idx], Xc, 1.0 / pyr.s[oc]) > p.outlier_px * p.outlier_px;
        }
        if (out[j] && !obs[j].p->bad) {
            map.erase_obs(obs[j].p, obs[j].k);
            st.n_outliers++;
        }
    }
    for (auto &po : pre_out)
        if (!po.first->bad && po.first->obs.count(po.second)) {
            map.erase_obs(po.first, po.second);
            st.n_outliers++;
        }
    // host observations under invdepth are exact by construction but may now be off if the
    // point was dropped elsewhere; nothing to do
    for (auto *mp : pts)
        if (!mp->bad) map.update_normal_depth(mp, pyr);
    delete loss;
    return st;
}

// M7: the same BA on the own kernel (slam/kernel/ba_kernel.h). Problem selection (host,
// up-front outliers, IMU chain, gauge), the two passes, the divergence guard and the write-back
// mirror run_ba line by line; only the solver differs. Kept as a separate copy so that the
// Ceres path stays byte-identical (dev_plan: new options default off).
BaStats run_ba_kern(Map &map, const std::vector<KeyFrame *> &free_kfs, const std::vector<KeyFrame *> &fixed_kfs,
                    const std::vector<MapPoint *> &pts, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p, int iters1,
                    int iters2, const ImuBa *imu, const IdMap<KeyFrame, char> *imu_scope)
{
    const int code = kernel_code(p.kernel);
    BaStats st;
    st.n_free = (int)free_kfs.size(), st.n_fixed = (int)fixed_kfs.size();
    kern::KProblem P;
    P.fx = cam.fx, P.fy = cam.fy, P.cx = cam.cx, P.cy = cam.cy;
    P.huber = std::sqrt(p.huber2);
    P.spherical = cam.spherical_residual();
    const bool inv = p.point == "invdepth";
    P.point_dim = inv ? 1 : 3;
    P.rho_min = 1e-6;
    if (g_stereo) put_mat(g_T_rl.R, P.R_rl), P.t_rl[0] = g_T_rl.t[0], P.t_rl[1] = g_T_rl.t[1], P.t_rl[2] = g_T_rl.t[2];
    FlatIdMap<KeyFrame, int> ci;  // keyframe -> camera index
    FlatIdMap<KeyFrame, bool> is_free;
    auto add_cam = [&](KeyFrame *k, bool fr) {
        kern::KCam c;
        put_cam(k->T_cw, &c);
        c.pose_free = fr;
        ci[k] = (int)P.cams.size();
        is_free[k] = fr;
        P.cams.push_back(c);
    };
    for (auto *k : free_kfs) add_cam(k, true);
    for (auto *k : fixed_kfs) add_cam(k, false);

    std::vector<KeyFrame *> host(pts.size(), nullptr);
    std::vector<int> kidx(pts.size(), -1);  // map point -> kernel point index (-1: not used)
    struct ORef {
        MapPoint *p;
        KeyFrame *k;
        int idx;
        size_t pi_idx;
    };
    std::vector<ORef> obs;
    std::vector<char> obs_right;  // parallel to obs / P.obs: stereo right observation
    bool has_hw_obs = false;
    std::vector<std::pair<int, size_t>> held_out;
    KeyFrame *holdout_kf = imu && imu->recovery_holdout ? free_kfs.back() : nullptr;
    std::vector<std::pair<MapPoint *, KeyFrame *>> pre_out;
    for (size_t i = 0; i < pts.size(); i++) {
        MapPoint *mp = pts[i];
        if (!mp->X.allFinite() || mp->bearing_only) continue;
        const auto &so = mp->obs;
        kern::KPoint kp;
        Vec3 bearing(0, 0, 1);
        double rho = 0;
        if (inv) {
            if (p.inv_host_fix) {
                const double th2 = p.outlier_px * p.outlier_px;
                int best_oct = 99;
                double best_chi2 = 1e18;
                for (auto &o : so) {
                    if (!is_free.count(o.first) || !is_free[o.first]) continue;
                    const Vec3 Xh_c = o.first->T_cw * mp->X;
                    if (Xh_c.z() <= 1e-3) continue;
                    const int oc = o.first->f->kps[o.second].octave;
                    const double c2 = visual_chi2(cam, o.first->f->kpu[o.second], Xh_c, 1.0 / pyr.s[oc]);
                    if (c2 > th2) continue;
                    const bool clean = c2 <= 4.0;
                    const int eff_oct = clean ? oc : (oc + 32);
                    if (eff_oct < best_oct || (eff_oct == best_oct && c2 < best_chi2)) {
                        best_oct = eff_oct;
                        best_chi2 = c2;
                        host[i] = o.first;
                    }
                }
            } else {
                int best_oct = 99;
                for (auto &o : so) {
                    if (!is_free.count(o.first) || !is_free[o.first]) continue;
                    const int oc = o.first->f->kps[o.second].octave;
                    if (oc < best_oct) best_oct = oc, host[i] = o.first;
                }
            }
            if (!host[i]) continue;
            const Vec3 Xh = host[i]->T_cw * mp->X;
            if (Xh.z() <= 1e-6) {
                host[i] = nullptr;
                continue;
            }
            const Vec2 n = cam.normalize(host[i]->f->kpu[mp->obs.at(host[i])]);
            bearing = Vec3(n.x(), n.y(), 1.0);
            rho = 1.0 / Xh.z();
            for (int c = 0; c < 3; c++) kp.b[c] = bearing[c];
            kp.rho = rho;
            kp.host = ci[host[i]];
        } else {
            for (int c = 0; c < 3; c++) kp.X[c] = mp->X[c];
        }
        const int pi = (int)P.pts.size();
        int n_res = 0;
        const Vec3 X0 = inv ? Vec3(host[i]->T_cw.inv() * Vec3(bearing / rho)) : mp->X;
        int n_history = 0;
        if (holdout_kf) {
            const auto sample = mp->obs.find(holdout_kf);
            if (sample != mp->obs.end() && sample->second % 10 == 0)
                for (const auto &o : so)
                    if (o.first->t < holdout_kf->t && ci.count(o.first) && (o.first->T_cw * X0).z() >= 1e-6)
                        ++n_history;
        }
        for (auto &o : so) {
            auto it = ci.find(o.first);
            if (it == ci.end()) continue;
            // Same feature-index split in both branches; the point still has two past factors.
            if (n_history >= 2 && o.first == holdout_kf) {
                held_out.push_back({o.second, i});
                continue;
            }
            const bool host_obs = inv && o.first == host[i];
            if (host_obs && !(g_stereo && o.first->f->has_depth(o.second))) continue;
            if (!host_obs && (o.first->T_cw * X0).z() < 1e-6) {
                pre_out.push_back({mp, o.first});
                continue;
            }
            const int oc = o.first->f->kps[o.second].octave;
            const Vec2 &u = o.first->f->kpu[o.second];
            const double rw = p.kb4_radial_weight > 0 ? kb4_radial_weight(cam, u) : 1.0;
            kern::KObs ko;
            ko.pt = pi, ko.cam = it->second, ko.u = u.x(), ko.v = u.y(), ko.inv_s = rw / pyr.s[oc];
            if (!host_obs) {
                P.obs.push_back(ko);
                obs.push_back({mp, o.first, o.second, i});
                obs_right.push_back(0);
                n_res++;
            }
            if (g_stereo && o.first->f->has_depth(o.second) &&
                (g_stereo_ba_max_z <= 0.0 || o.first->f->depth[o.second] <= g_stereo_ba_max_z)) {
                const Vec2 &ur = o.first->f->kpr[o.second];
                const double z_r = o.first->f->depth[o.second];
                const double zw = (g_stereo_ba_weight_z > 0.0 && z_r > g_stereo_ba_weight_z) ? (g_stereo_ba_weight_z / z_r) : 1.0;
                const double rw_r = p.kb4_radial_weight > 0 ? kb4_radial_weight(cam, ur) : 1.0;
                const Features &f = *o.first->f;
                const bool hw = !f.depth_sigma.empty();
                has_hw_obs |= hw;
                ko.u = ur.x(), ko.v = ur.y(), ko.right = 1;
                ko.inv_s = hw ? depth_inv_s(cam, f, o.second, pyr.s[oc]) : zw * rw_r / pyr.s[oc];
                P.obs.push_back(ko);
                obs.push_back({mp, o.first, o.second, i});
                obs_right.push_back(1);
                n_res++;
            }
        }
        if (n_res == 0) {
            if (inv) host[i] = nullptr;
            continue;
        }
        kidx[i] = pi;
        P.pts.push_back(kp);
        st.n_points++;
    }
    st.n_obs = (int)obs.size();
    if (has_hw_obs) fit_depth_weights(&P.obs);
    // IMU factors: free keyframe <- time predecessor
    FlatIdMap<KeyFrame, int> vbi;
    FlatIdMap<KeyFrame, KeyFrame *> imu_pred;
    std::unordered_set<const KeyFrame *> has_imu_fac;
    struct CullTrialLink {
        KeyFrame *ki, *kj;
        size_t full_idx;
        kern::KImuRot rot;
    };
    std::vector<CullTrialLink> trial_links;
    std::vector<KeyFrame *> rot_predecessors;
    std::unordered_set<const KeyFrame *> rot_only_cams;
    const char *trial_path = std::getenv("LS_BA_CULL_BRIDGE_SNAPSHOT");
    static bool trial_logged = false;
    const bool log_trial = trial_path && *trial_path && imu && imu->cull_bridge_s > 0 && !trial_logged;
    if (log_trial && (imu->cull_bridge_rot_only || inv || g_stereo || imu->recovery_holdout ||
                      imu->zupt_sigma > 0 || imu->use_wheel || imu->wheel_rel || imu->use_lidar2d_ba))
        throw std::invalid_argument("cull bridge snapshot needs full bridge mode and mono XYZ visual-inertial BA only");
    int recovery_boundary = 0;
    if (imu && imu->imu && !imu->imu->empty()) {
        const SE3 T_cb = imu->T_bc.inv();
        put_mat(T_cb.R, P.R_cb);
        for (int c = 0; c < 3; c++) P.t_cb[c] = T_cb.t[c], P.G[c] = imu->G[c];
        for (size_t i = 1; i < imu->chain.size(); i++) imu_pred[imu->chain[i]] = imu->chain[i - 1];
        const auto &pred = imu_pred;
        auto vb_of = [&](KeyFrame *k, bool fixed) -> int {
            auto it = vbi.find(k);
            if (it != vbi.end()) return it->second;
            kern::KVb v;
            for (int c = 0; c < 3; c++) v.x[c] = k->v[c], v.x[3 + c] = k->ba[c], v.x[6 + c] = k->bg[c];
            v.free = !fixed;
            vbi[k] = (int)P.vbs.size();
            P.vbs.push_back(v);
            return vbi[k];
        };
        std::unordered_set<const KeyFrame *> wrel_adj_ok;
        std::unordered_map<const KeyFrame *, std::pair<double, double>> wrel_adj_info;  // (dist, rot_rad)
        auto try_add_wrel = [&](KeyFrame *ki, KeyFrame *kj, int ci_i, int ci_j, double min_dist,
                                double *out_dist = nullptr, double *out_rot = nullptr) -> bool {
            Mat3 dRw;
            Vec3 dpw;
            double dist = 0.0, mdw = 0.0, sdw = 0.0;
            if (!wheel_gyro_delta(*imu->imu, *imu->odom, ki->t, kj->t, ki->bg, imu->T_bi, imu->wheel_scale,
                                  &dRw, &dpw, &dist, &mdw, &sdw))
                return false;
            if (dist < min_dist) return false;
            double sig = imu->wheel_rel_sigma0 + imu->wheel_rel_sigma_k * dist;
            double rot_rad = 0.0;
            if (imu->wheel_rel_adapt || out_rot) {
                const double c = std::max(-1.0, std::min(1.0, 0.5 * (dRw.trace() - 1.0)));
                rot_rad = std::acos(c);
            }
            double sig_rot_term = 0.0;
            if (imu->wheel_rel_adapt) {
                const double slip_lim = imu->wheel_slip_w > 0.0 ? imu->wheel_slip_w : 0.3;
                if (mdw > slip_lim || sdw > 0.5 * std::max(0.2, slip_lim)) return false;
                const SE3 Ti = ki->T_cw.inv() * imu->T_bc.inv();
                const SE3 Tj = kj->T_cw.inv() * imu->T_bc.inv();
                const Vec3 dp_vis = Ti.R.transpose() * (Tj.t - Ti.t);
                const double nw = dpw.norm(), nv = dp_vis.norm();
                if (nw > 0.08 && nv > 0.08) {
                    if (dp_vis.dot(dpw) < 0.0) return false;
                    if (std::abs(std::log(nv / nw)) > 0.7) return false;
                }
                const double dt = std::max(0.0, kj->t - ki->t);
                sig_rot_term = imu->wheel_rel_rot_k * rot_rad;
                sig += sig_rot_term + 0.5 * sdw * dt;
            }
            kern::KWheelRel wr;
            wr.ci = ci_i, wr.cj = ci_j;
            for (int c = 0; c < 3; c++) wr.dp[c] = dpw[c];
            wr.w = 1.0 / sig;
            if (imu->wheel_rel_aniso_lat > 0.0) {
                // Anisotropic body-frame weighting: tight along chord/forward (scale direction),
                // relaxed laterally perpendicular to chord (yaw/extrinsic uncertainty on turns).
                const double sig_fwd = std::max(1e-4, sig - 0.75 * sig_rot_term);
                const double sig_lat =
                    std::max(1e-4, sig_fwd * imu->wheel_rel_aniso_lat + sig_rot_term +
                                       imu->wheel_rel_aniso_rot_k * rot_rad * std::max(dist, 0.25));
                const double sig_z = std::max(1e-4, sig_fwd * imu->wheel_rel_aniso_z);
                const Vec3 u_z = imu->T_bi.R.row(2).transpose().normalized();
                const Vec3 d_horiz = dpw - dpw.dot(u_z) * u_z;
                Vec3 u_fwd = (d_horiz.norm() > 0.02) ? d_horiz.normalized()
                                                     : imu->T_bi.R.row(0).transpose().normalized();
                Vec3 u_lat = u_z.cross(u_fwd);
                if (u_lat.norm() < 1e-6) u_lat = imu->T_bi.R.row(1).transpose();
                u_lat.normalize();
                u_fwd = u_lat.cross(u_z).normalized();
                const Vec3 rows[3] = {u_fwd / sig_fwd, u_lat / sig_lat, u_z / sig_z};
                for (int r = 0; r < 3; r++)
                    for (int c = 0; c < 3; c++) wr.W[3 * r + c] = rows[r][c];
                wr.use_W = 1;
            }
            wr.huber = imu->wheel_huber;
            P.wrels.push_back(wr);
            if (out_dist) *out_dist = dist;
            if (out_rot) *out_rot = rot_rad;
            return true;
        };
        KeyFrame *diag_cur_kf = nullptr;
        for (KeyFrame *fk : free_kfs)
            if (!diag_cur_kf || fk->t > diag_cur_kf->t) diag_cur_kf = fk;
        for (KeyFrame *kj : free_kfs) {
            if (imu_scope && !imu_scope->count(kj)) continue;
            auto pi = pred.find(kj);
            if (!kj->has_imu || kj->imu_break || pi == pred.end()) continue;
            KeyFrame *ki = pi->second;
            const double idt = kj->t - ki->t;
            if (!ki->has_imu) continue;
            const bool is_old_j = diag_cur_kf && (diag_cur_kf->t - kj->t) > 5.0;
            const bool is_old_i = diag_cur_kf && (diag_cur_kf->t - ki->t) > 5.0;
            const int prev_gap = st.n_imu_gap;
            ImuPreint pre;
            if (!ba_preintegrate(*imu, *ki, *kj, st, &pre)) {
                if (st.n_imu_gap > prev_gap) {
                    if (is_old_j) st.n_imu_gap_old++;
                    else st.n_imu_gap_recent++;
                }
                continue;
            }
            if (!ci.count(ki)) {
                add_cam(ki, false);  // predecessor outside the window: fixed
                if (idt > imu->max_dt && imu->cull_bridge_rot_only) rot_only_cams.insert(ki);
            }
            if (idt <= imu->max_dt) rot_only_cams.erase(ki);
            // Predecessor outside imu_scope has no incoming IMU factor; keep its v/ba/bg fixed as a boundary.
            const bool fi = !is_free[ki] || (imu_scope && !imu_scope->count(ki));
            if (is_old_j) st.n_imu_old_fac++;
            if (fi) {
                st.n_imu_bnd++;
                if (is_old_i) st.n_imu_bnd_old++;
            }
            if (idt > imu->max_dt && (imu->cull_bridge_rot_only || log_trial)) {
                kern::KImuRot rot;
                rot.ci = ci[ki], rot.cj = ci[kj], rot.huber = imu->imu_huber;
                put_mat(pre.dR, rot.dR), put_mat(pre.J_R_bg, rot.JRbg);
                // Whiten the rotation marginal, not the conditional from the full information matrix.
                const Eigen::LLT<Mat3> llt(pre.cov.topLeftCorner<3, 3>());
                if (llt.info() != Eigen::Success) throw std::runtime_error("invalid rotation covariance in cull bridge");
                put_mat(llt.matrixL().solve(Mat3::Identity()), rot.W);
                for (int c = 0; c < 3; c++) rot.bg[c] = pre.bg[c];
                if (imu->cull_bridge_rot_only) {
                    P.imu_rots.push_back(rot);
                    rot_predecessors.push_back(ki);
                    ++st.n_imu_cull_rot;
                    continue;
                }
                trial_links.push_back({ki, kj, P.imus.size(), rot});
            }
            if (holdout_kf && fi) ++recovery_boundary;
            kern::KImu f;
            f.ci = ci[ki], f.cj = ci[kj];
            f.vi = vb_of(ki, fi), f.vj = vb_of(kj, false);
            f.dt = pre.dt;
            put_mat(pre.dR, f.dR), put_mat(pre.J_R_bg, f.JRbg), put_mat(pre.J_v_ba, f.Jvba), put_mat(pre.J_v_bg, f.Jvbg);
            put_mat(pre.J_p_ba, f.Jpba), put_mat(pre.J_p_bg, f.Jpbg);
            for (int c = 0; c < 3; c++) f.dv[c] = pre.dv[c], f.dp[c] = pre.dp[c], f.ba[c] = pre.ba[c], f.bg[c] = pre.bg[c];
            for (int r = 0; r < 9; r++)
                for (int c = 0; c < 9; c++) f.Linv[9 * r + c] = pre.Linv(r, c);
            f.wa = 1.0 / (pre.noise.acc_w * std::sqrt(pre.dt));
            if (fi && imu->bnd_wa_k > 1.0) f.wa /= imu->bnd_wa_k;
            f.wg = 1.0 / (pre.noise.gyr_w * std::sqrt(pre.dt));
            f.huber = imu->imu_huber;
            P.imus.push_back(f);
            has_imu_fac.insert(kj);
            st.n_imu++;
            if (imu->wheel_rel && imu->odom && idt <= imu->max_dt) {
                double adj_d = 0.0, adj_r = 0.0;
                if (try_add_wrel(ki, kj, f.ci, f.cj, 0.0,
                                 imu->wheel_rel_span_m > 0.0 ? &adj_d : nullptr,
                                 imu->wheel_rel_span_m > 0.0 ? &adj_r : nullptr)) {
                    wrel_adj_ok.insert(kj);
                    if (imu->wheel_rel_span_m > 0.0) wrel_adj_info[kj] = {adj_d, adj_r};
                }
            }
        }
        // Diagnose whether the contiguous temporal chain backwards from cur_kf hits a gap inside free_kfs
        {
            KeyFrame *walk = diag_cur_kf;
            for (int step = 0; step < (int)free_kfs.size() && walk; step++) {
                if (!walk->has_imu || walk->imu_break) break;
                auto pi = pred.find(walk);
                if (pi == pred.end()) break;
                KeyFrame *pw = pi->second;
                if (!pw || !pw->has_imu) break;
                if (walk->t - pw->t > imu->max_dt) {
                    st.n_imu_gap_chain++;
                    break;
                }
                if (!is_free.count(pw) || !is_free[pw]) break;
                walk = pw;
            }
        }
        for (size_t j = 0; j < rot_predecessors.size(); j++) {
            const auto vi = vbi.find(rot_predecessors[j]);
            if (vi != vbi.end()) P.imu_rots[j].vi = vi->second;
        }
        if (imu->wheel_rel && imu->odom && imu->wheel_rel_span_m > 0.0) {
            const double target_m = imu->wheel_rel_span_m;
            const double max_rot = imu->wheel_rel_span_max_rot;
            for (KeyFrame *kj : free_kfs) {
                if (!kj->has_imu || !ci.count(kj) || !wrel_adj_ok.count(kj)) continue;
                KeyFrame *cur = kj;
                KeyFrame *best_i = nullptr;
                double cum_d = 0.0, cum_r = 0.0;
                for (int step = 1; step <= 20; step++) {
                    if (cur->imu_break || !wrel_adj_ok.count(cur)) break;
                    auto it_info = wrel_adj_info.find(cur);
                    if (it_info == wrel_adj_info.end()) break;
                    const double next_r = cum_r + it_info->second.second;
                    if (max_rot > 0.0 && next_r > max_rot) break;
                    auto pi = pred.find(cur);
                    if (pi == pred.end()) break;
                    KeyFrame *prev = pi->second;
                    if (!prev || prev->bad || !ci.count(prev)) break;
                    if (kj->t - prev->t > 3.0) break;
                    cum_d += it_info->second.first;
                    cum_r = next_r;
                    cur = prev;
                    if (step >= 2) best_i = cur;
                    if (step >= 2 && cum_d >= target_m) break;
                }
                if (best_i && cum_d >= 0.5 * target_m)
                    try_add_wrel(best_i, kj, ci[best_i], ci[kj], 0.5 * target_m);
            }
        } else if (imu->wheel_rel && imu->odom && imu->wheel_rel_span > 1) {
            for (KeyFrame *kj : free_kfs) {
                if (!kj->has_imu || !ci.count(kj) || !wrel_adj_ok.count(kj)) continue;
                KeyFrame *cur = kj;
                KeyFrame *best_i = nullptr;
                for (int step = 1; step <= imu->wheel_rel_span; step++) {
                    if (cur->imu_break || !wrel_adj_ok.count(cur)) break;
                    auto pi = pred.find(cur);
                    if (pi == pred.end()) break;
                    KeyFrame *prev = pi->second;
                    if (!prev || prev->bad || !ci.count(prev)) break;
                    if (kj->t - prev->t > 3.0) break;
                    cur = prev;
                    if (step >= 2) best_i = cur;
                }
                if (best_i) try_add_wrel(best_i, kj, ci[best_i], ci[kj], 0.25);
            }
        }
        if (imu->use_lidar2d_ba && imu->lidar2d_ba_sigma > 0.0) {
            const double inv_smin2 = 1.0 / (imu->lidar2d_ba_sigma * imu->lidar2d_ba_sigma);
            const double min_tr = (imu->lidar2d_ba_span_m > 0.0 && imu->lidar2d_ba_span_max_rot > 0.0 &&
                                   imu->lidar2d_ba_span_max_rot < M_PI)
                                      ? (1.0 + 2.0 * std::cos(imu->lidar2d_ba_span_max_rot))
                                      : -2.0;
            for (size_t i = 1; i < imu->chain.size(); i++) {
                KeyFrame *kj = imu->chain[i];
                if (!kj || kj->bad || kj->imu_break || !kj->has_lidar2d || !ci.count(kj)) continue;
                KeyFrame *ki = nullptr;
                if (imu->lidar2d_ba_span_m <= 0.0) {
                    KeyFrame *cand = imu->chain[i - 1];
                    if (!cand || cand->bad || !cand->has_lidar2d || !ci.count(cand)) continue;
                    if (kj->t - cand->t <= 0.0 || kj->t - cand->t > 2.5) continue;
                    if (!is_free[cand] && !is_free[kj]) continue;
                    ki = cand;
                } else {
                    for (int k = (int)i - 1; k >= 0; k--) {
                        KeyFrame *cand = imu->chain[(size_t)k];
                        if (!cand || cand->bad) break;
                        if (kj->t - cand->t > 2.5) break;
                        if (cand->has_lidar2d) {
                            if (min_tr > -1.5) {
                                const double tr = (cand->T_wb_lidar.R.transpose() * kj->T_wb_lidar.R).trace();
                                if (tr < min_tr) break;
                            }
                            if (ci.count(cand) && (is_free[cand] || is_free[kj])) {
                                const Vec3 dp0 = cand->T_wb_lidar.R.transpose() * (kj->T_wb_lidar.t - cand->T_wb_lidar.t);
                                if (dp0.allFinite() && dp0.norm() <= 3.0 && dp0.head<2>().norm() >= imu->lidar2d_ba_span_m) {
                                    ki = cand;
                                    break;
                                }
                            }
                        }
                        if (cand->imu_break) break;
                    }
                    if (!ki) continue;
                }
                const Vec3 dp = ki->T_wb_lidar.R.transpose() * (kj->T_wb_lidar.t - ki->T_wb_lidar.t);
                if (!dp.allFinite() || dp.norm() > 3.0) continue;
                // Planar 2x2 ICP Hessian embedded in 3x3 (z unconstrained for VIO), rotated to body_i
                Mat3 Hw = Mat3::Zero();
                Hw.topLeftCorner<2, 2>() = kj->lidar_Lambda.topLeftCorner<2, 2>();
                const double scale_div = std::max(10.0, (double)kj->lidar_n_inl / 10.0);
                const Mat3 Hb = (ki->T_wb_lidar.R.transpose() * Hw * ki->T_wb_lidar.R) / scale_div;
                Eigen::SelfAdjointEigenSolver<Mat3> es(Hb);
                if (es.info() != Eigen::Success) continue;
                const Vec3 evals = es.eigenvalues();
                const Mat3 evecs = es.eigenvectors();
                Vec3 sv;
                for (int k = 0; k < 3; k++) sv[k] = std::sqrt(std::max(0.0, std::min(inv_smin2, evals[k])));
                if (sv.maxCoeff() < 1e-3) continue;
                const Mat3 W = sv.asDiagonal() * evecs.transpose();
                kern::KWheelRel lr;
                lr.ci = ci[ki];
                lr.cj = ci[kj];
                for (int c = 0; c < 3; c++) lr.dp[c] = dp[c];
                lr.w = 1.0;
                lr.huber = imu->lidar2d_ba_huber;
                put_mat(W, lr.W);
                lr.use_W = 1;
                P.wrels.push_back(lr);
            }
        }
        if (imu->zupt_sigma > 0)
            for (KeyFrame *k : free_kfs)
                if (k->still && vbi.count(k)) P.zupts.push_back({vbi[k], 1.0 / imu->zupt_sigma, imu->zupt_huber});
        if (imu->use_wheel)
            for (KeyFrame *k : free_kfs)
                if (k->has_wheel && vbi.count(k) && ci.count(k)) {
                    kern::KWheel w;
                    w.cam = ci[k], w.vb = vbi[k];
                    put_mat(imu->T_bi.R * imu->T_bc.R, w.Rbic);
                    const double vx = imu->wheel_scale * k->wheel_vx, wz = k->wheel_wz;
                    w.vpred[0] = vx - wz * imu->T_bi.t.y(), w.vpred[1] = wz * imu->T_bi.t.x(), w.vpred[2] = 0.0;
                    w.w[0] = 1.0 / imu->wheel_sigma_v, w.w[1] = w.w[2] = 1.0 / imu->wheel_sigma_nh;
                    w.huber = imu->wheel_huber;
                    P.wheels.push_back(w);
                }
    }
    // gauge
    bool any_fixed = false;
    for (auto &kv : is_free)
        if (!kv.second && !rot_only_cams.count(kv.first)) any_fixed = true;
    if (!any_fixed && !free_kfs.empty()) {
        KeyFrame *k0 = *std::min_element(free_kfs.begin(), free_kfs.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
        P.cams[ci[k0]].pose_free = 0;
    }
    if (obs.empty()) return st;

    auto pose_of = [&](KeyFrame *k) { return get_cam(P.cams[ci[k]]); };
    auto point_of = [&](size_t i) -> Vec3 {
        const kern::KPoint &q = P.pts[kidx[i]];
        if (inv) return pose_of(host[i]).inv() * Vec3(Vec3(q.b[0], q.b[1], q.b[2]) / q.rho);
        return Vec3(q.X[0], q.X[1], q.X[2]);
    };
    auto right_chi2 = [&](const SE3 &T, const Vec3 &X, KeyFrame *k, int idx, double inv_s) {
        const Vec3 Xr = g_T_rl * (T * X);
        return Xr.z() <= 0 ? 1e18 : visual_chi2(cam, k->f->kpr[idx], Xr, inv_s);
    };
    auto is_outlier = [&](size_t j) {
        const ORef &o = obs[j];
        const Vec3 Xc = pose_of(o.k) * point_of(o.pi_idx);
        if (Xc.z() <= 0) return true;
        const int oc = o.k->f->kps[o.idx].octave;
        if (obs_right[j]) {
            const double scale = o.k->f->depth_sigma.empty() ? 1.0 / pyr.s[oc] : P.obs[j].inv_s;
            return right_chi2(pose_of(o.k), point_of(o.pi_idx), o.k, o.idx, scale) > p.outlier_px * p.outlier_px;
        }
        return visual_chi2(cam, o.k->f->kpu[o.idx], Xc, 1.0 / pyr.s[oc]) > p.outlier_px * p.outlier_px;
    };

    kern::KOptions ko;
    ko.max_iters = iters1;
    ko.model_stop = p.model_stop;
    ko.max_ops = p.max_ops;
    ko.dogleg = p.dogleg != 0;
    ko.dl_full = p.dogleg == 2;
    if (ko.dl_full) ko.dl_rej_raise = 0;
    // LS_DL_SHADOW="init,grow,raise,floor,radius,full;...": also solve a copy of each LM pass with dogleg
    // variants and log both results (trajectory unaffected). LS_DL_TRACE=1 adds per-iteration lines.
    const char *shadow_env = p.dogleg ? nullptr : std::getenv("LS_DL_SHADOW");
    auto shadow = [&](int pass, const kern::KProblem &Pin, const kern::KResult &lm) {
        if (!shadow_env) return;
        std::string spec(shadow_env);
        size_t b = 0;
        for (int v = 0; b <= spec.size(); v++) {
            size_t e = spec.find(';', b);
            if (e == std::string::npos) e = spec.size();
            kern::KOptions so = ko;
            so.dogleg = true;
            so.dl_trace = std::getenv("LS_DL_TRACE") != nullptr;
            int full = 0;
            std::sscanf(spec.substr(b, e - b).c_str(), "%d,%lf,%d,%lf,%lf,%d", &so.dl_init, &so.dl_grow, &so.dl_rej_raise, &so.dl_mu_floor,
                        &so.dl_init_radius, &full);
            so.dl_full = full != 0;
            kern::KProblem Pc = Pin;
            const kern::KResult d = kern_ba(code, Pc, so);
            std::fprintf(stderr, "dlsh %d %d lm %d %d %.6g %.6g dl %d %d %.6g %d", pass, v, lm.iterations, lm.successful, lm.cost0, lm.cost1,
                         d.iterations, d.successful, d.cost1, d.usable ? 1 : 0);
            for (int k = 0; k < 10; k++) std::fprintf(stderr, " %d", d.dl[k]);
            std::fprintf(stderr, " %s\n", d.message);
            b = e + 1;
        }
    };
    const char *imu_shadow_path = std::getenv("LS_BA_IMU_SHADOW");
    const bool do_imu_shadow = imu_shadow_path && imu_shadow_path[0] != '\0' && imu != nullptr && !P.imus.empty();
    ko.compute_ba_sigma = do_imu_shadow;
    const char *rec_shadow_path = std::getenv("LS_BA_RECOVERY_SHADOW");
    // Keep a short tail so the same future-prediction audit can score timer expiry.
    constexpr double recovery_audit_tail_s = 4.0;
    const bool log_recovery = rec_shadow_path && rec_shadow_path[0] != '\0' && imu && imu->recovery_until > 0.0 &&
                              !P.imus.empty() && free_kfs.back()->t >= imu->recovery_since &&
                              free_kfs.back()->t <= imu->recovery_until + recovery_audit_tail_s;
    const kern::KProblem P_imu_init = (do_imu_shadow || log_recovery) ? P : kern::KProblem();
    const kern::KProblem P_cull_init = trial_links.empty() ? kern::KProblem() : P;
    const kern::KProblem P_pass1 = shadow_env ? P : kern::KProblem();
    kern::KResult r1 = kern_ba(code, P, ko), r = r1;
    shadow(1, P_pass1, r1);
    st.cost0 = r1.cost0;
    KernelStats &ks = kernel_stats();
    ks.ba_iters += r1.iterations, ks.ba_dim = std::max(ks.ba_dim, r1.n_dim);
    ks.ba_arena = std::max(ks.ba_arena, r1.arena_bytes);
    ks.ba_idm = std::max(ks.ba_idm, r1.idm_bytes);
    if (std::getenv("LS_BA_DEBUG"))
        std::fprintf(stderr, "kern ba pass1: %s it %d ok %d inv %d cost %g -> %g dim %d arena %zu\n", r1.message, r1.iterations, r1.successful,
                     r1.invalid, r1.cost0, r1.cost1, r1.n_dim, r1.arena_bytes);
    std::vector<char> out(obs.size(), 0);
    for (size_t j = 0; j < obs.size(); j++)
        if (is_outlier(j)) {
            out[j] = 1;
            P.obs[j].active = 0;
        }
    const bool any_res = std::any_of(P.obs.begin(), P.obs.end(), [](const kern::KObs &o) { return o.active != 0; }) || !P.imus.empty() ||
                         !P.imu_rots.empty() ||
                         !P.zupts.empty() || !P.wheels.empty() || !P.wrels.empty();
    if (any_res) {
        ko.max_iters = iters2;
        const kern::KProblem P_pass2 = shadow_env ? P : kern::KProblem();
        r = kern_ba(code, P, ko);
        shadow(2, P_pass2, r);
        ks.ba_iters += r.iterations, ks.ba_dim = std::max(ks.ba_dim, r.n_dim);
        ks.ba_arena = std::max(ks.ba_arena, r.arena_bytes);
        ks.ba_idm = std::max(ks.ba_idm, r.idm_bytes);
        if (std::getenv("LS_BA_DEBUG"))
            std::fprintf(stderr, "kern ba pass2: %s it %d ok %d inv %d cost %g -> %g\n", r.message, r.iterations, r.successful, r.invalid, r.cost0,
                         r.cost1);
    }
    st.cost1 = r.cost1;
    auto reject_reason = [&](const kern::KProblem &trial, double cost0, const kern::KResult &result) -> std::string {
        if (!std::isfinite(cost0) || !std::isfinite(result.cost1) || !result.usable) {
            char b[200];
            std::snprintf(b, sizeof b, "cost not finite / unusable (cost0 %g cost1 %g, %s)", cost0, result.cost1, result.message);
            return b;
        }
        for (auto *k : free_kfs) {
            const SE3 Tn = get_cam(trial.cams[ci[k]]);
            const double depth = std::max(1e-6, k->median_depth());
            const double move = (Tn.center() - k->T_cw.center()).norm();
            const double rot = Eigen::AngleAxisd(Tn.R * k->T_cw.R.transpose()).angle() * 180.0 / M_PI;
            if (!Tn.t.allFinite() || move > p.guard_move * depth || rot > p.guard_rot_deg) {
                char b[160];
                std::snprintf(b, sizeof b, "keyframe %ld moved %.3f (depth %.3f) rotated %.1f deg", k->id, move, depth, rot);
                return b;
            }
        }
        return {};
    };
    st.reject_reason = reject_reason(P, st.cost0, r);
    st.rejected = !st.reject_reason.empty();
    auto solve_shadow = [&](kern::KProblem &trial, double *cost0 = nullptr) {
        kern::KOptions options = ko;
        options.max_iters = iters1;
        kern::KResult result = kern_ba(code, trial, options);
        if (cost0) *cost0 = result.cost0;
        auto pose = [&](KeyFrame *k) { return get_cam(trial.cams[ci[k]]); };
        for (size_t j = 0; j < obs.size(); j++) {
            const ORef &o = obs[j];
            const size_t i = o.pi_idx;
            const kern::KPoint &q = trial.pts[kidx[i]];
            const Vec3 point = inv ? pose(host[i]).inv() * Vec3(Vec3(q.b[0], q.b[1], q.b[2]) / q.rho)
                                   : Vec3(q.X[0], q.X[1], q.X[2]);
            const SE3 T = pose(o.k);
            const Vec3 Xc = T * point;
            const int oc = o.k->f->kps[o.idx].octave;
            const bool bad = Xc.z() <= 0 || (obs_right[j]
                ? right_chi2(T, point, o.k, o.idx, o.k->f->depth_sigma.empty() ? 1.0 / pyr.s[oc] : trial.obs[j].inv_s) >
                      p.outlier_px * p.outlier_px
                : visual_chi2(cam, o.k->f->kpu[o.idx], Xc, 1.0 / pyr.s[oc]) > p.outlier_px * p.outlier_px);
            if (bad) trial.obs[j].active = 0;
        }
        if (!trial.imus.empty() || !trial.imu_rots.empty() || !trial.zupts.empty() || !trial.wheels.empty() || !trial.wrels.empty() ||
            std::any_of(trial.obs.begin(), trial.obs.end(), [](const kern::KObs &o) { return o.active != 0; })) {
            options.max_iters = iters2;
            result = kern_ba(code, trial, options);
        }
        return result;
    };
    if (!trial_links.empty()) {
        kern::KProblem base = P_cull_init;
        for (auto it = trial_links.rbegin(); it != trial_links.rend(); ++it)
            base.imus.erase(base.imus.begin() + it->full_idx);
        std::vector<char> used_vb(base.vbs.size(), 0);
        bool have_fixed = !fixed_kfs.empty();
        for (const kern::KImu &f : base.imus) {
            used_vb[f.vi] = used_vb[f.vj] = 1;
            have_fixed |= !base.cams[f.ci].pose_free;
        }
        for (size_t j = 0; j < base.vbs.size(); j++)
            if (!used_vb[j]) base.vbs[j].free = 0;
        if (!have_fixed) base.cams[ci[free_kfs.front()]].pose_free = 0;
        kern::KProblem rot = base;
        for (const CullTrialLink &link : trial_links) {
            kern::KImuRot f = link.rot;
            const int vi = P_cull_init.imus[link.full_idx].vi;
            if (used_vb[vi]) f.vi = vi;
            rot.imu_rots.push_back(f);
        }
        double cbase, crot;
        const kern::KResult rbase = solve_shadow(base, &cbase), rrot = solve_shadow(rot, &crot);
        std::unique_ptr<FILE, decltype(&std::fclose)> fp(std::fopen(trial_path, "w"), std::fclose);
        if (!fp) throw std::runtime_error(std::string("cannot open cull bridge snapshot CSV: ") + trial_path);
        std::fputs("ba_t,ki_t,kj_t,mode,ok,n_short,n_bridge,n_visual,n_active,visual_rmse50_px,"
                   "dx,dy,dz,qx,qy,qz,qw\n", fp.get());
        auto report = [&](const kern::KProblem &trial, const char *mode, bool ok, size_t bridges) {
            double err2 = 0;
            int n_active = 0;
            for (const kern::KObs &o : trial.obs) {
                const double *x = trial.pts[o.pt].X;
                const Vec3 Xc = get_cam(trial.cams[o.cam]) * Vec3(x[0], x[1], x[2]);
                const double e2 = Xc.z() > 0 ? (cam.project(Xc) - Vec2(o.u, o.v)).squaredNorm() : 2500.0;
                err2 += std::min(2500.0, e2);
                n_active += o.active != 0;
            }
            const SE3 T_cb = imu->T_bc.inv();
            for (const CullTrialLink &link : trial_links) {
                const SE3 Ti = get_cam(trial.cams[link.rot.ci]).inv() * T_cb;
                const SE3 Tj = get_cam(trial.cams[link.rot.cj]).inv() * T_cb;
                const SE3 Tij = Ti.inv() * Tj;
                const Eigen::Quaterniond q = Tij.q();
                std::fprintf(fp.get(), "%.9f,%.9f,%.9f,%s,%d,%zu,%zu,%zu,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                             free_kfs.back()->t, link.ki->t, link.kj->t, mode, ok ? 1 : 0, base.imus.size(), bridges,
                             trial.obs.size(), n_active, std::sqrt(err2 / trial.obs.size()), Tij.t.x(), Tij.t.y(), Tij.t.z(),
                             q.x(), q.y(), q.z(), q.w());
            }
        };
        report(base, "control", reject_reason(base, cbase, rbase).empty(), 0);
        report(rot, "rotation", reject_reason(rot, crot, rrot).empty(), trial_links.size());
        report(P, "bridge", !st.rejected, trial_links.size());
        if (std::fflush(fp.get()) != 0) throw std::runtime_error(std::string("cannot write cull bridge snapshot CSV: ") + trial_path);
        trial_logged = true;
    }
    auto log_imu_shadows = [&] {
        if (!do_imu_shadow && !log_recovery) return;
        static int s_ba_idx = 0;
        static FILE *s_ba_fp = nullptr;
        static FILE *s_kf_fp = nullptr;
        if (do_imu_shadow && !s_ba_fp) {
            s_ba_fp = std::fopen(imu_shadow_path, "w");
            std::string kf_path = std::string(imu_shadow_path) + ".kf.csv";
            s_kf_fp = std::fopen(kf_path.c_str(), "w");
            if (s_ba_fp) {
                std::fprintf(s_ba_fp,
                             "ba_idx,cur_id,cur_t,n_free,n_fixed,n_imu,n_imu_gap,live_rej,noimu_ok,"
                             "l_all_pre,l_all_imu,l_all_noimu,l_free_pre,l_free_imu,l_free_noimu,"
                             "max_dp_mm,mean_dp_mm,cur_dp_mm,cur_v_pre,cur_v_imu,"
                             "cur_ba_x,cur_ba_y,cur_ba_z,cur_bg_x,cur_bg_y,cur_bg_z,"
                             "cur_sig_ba_x,cur_sig_ba_y,cur_sig_ba_z,cur_sig_ba_norm\n");
            }
            if (s_kf_fp) {
                std::fprintf(s_kf_fp,
                             "ba_idx,cur_id,cur_t,kf_id,kf_t,has_imu_fac,pred_id,pred_t,pred_dt,imu_after_gap,"
                             "p_pre_x,p_pre_y,p_pre_z,p_imu_x,p_imu_y,p_imu_z,p_noimu_x,p_noimu_y,p_noimu_z,"
                             "step_pre,step_imu,step_noimu,"
                             "v_pre_x,v_pre_y,v_pre_z,v_imu_x,v_imu_y,v_imu_z,"
                             "ba_pre_x,ba_pre_y,ba_pre_z,ba_imu_x,ba_imu_y,ba_imu_z,"
                             "sig_ba_x,sig_ba_y,sig_ba_z,sig_ba_norm\n");
            }
        }
        kern::KProblem Pno = P_imu_init;
        Pno.imus.clear();
        Pno.imu_rots.clear();
        Pno.vbs.clear();
        Pno.zupts.clear();
        Pno.wheels.clear();
        Pno.wrels.clear();
        const kern::KResult rno = solve_shadow(Pno);
        const SE3 T_cb = imu->T_bc.inv();
        auto wb_pre = [&](KeyFrame *k) -> Vec3 { return (k->T_cw.inv() * T_cb).t; };
        auto wb_imu = [&](KeyFrame *k) -> Vec3 { return (pose_of(k).inv() * T_cb).t; };
        auto wb_no = [&](KeyFrame *k) -> Vec3 { return (get_cam(Pno.cams[ci[k]]).inv() * T_cb).t; };

        if (log_recovery) {
            static FILE *poses = std::fopen(rec_shadow_path, "w");
            static FILE *states = std::fopen((std::string(rec_shadow_path) + ".states.csv").c_str(), "w");
            static bool headers = false;
            if (!headers) {
                if (!poses || !states) {
                    std::fprintf(stderr, "cannot open recovery shadow CSVs at %s\n", rec_shadow_path);
                } else {
                    std::fputs("t,kf_id,kf_t,n_obs,ok,px,py,pz,qx,qy,qz,qw\n", poses);
                    std::fputs("t,kf_id,trigger_t,until,mode,ok,px,py,pz,qx,qy,qz,qw,vx,vy,vz,bax,bay,baz,bgx,bgy,bgz\n", states);
                }
                headers = true;
            }
            if (poses && states) {
                KeyFrame *latest = free_kfs.back();
                auto write_pose = [](FILE *fp, const SE3 &T) {
                    const Eigen::Quaterniond q = T.q();
                    std::fprintf(fp, ",%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g",
                                 T.t.x(), T.t.y(), T.t.z(), q.x(), q.y(), q.z(), q.w());
                };
                std::vector<int> counts(Pno.cams.size(), 0);
                for (const kern::KObs &o : Pno.obs)
                    if (o.active) ++counts[o.cam];
                const bool visual_ok = rno.usable && std::isfinite(rno.cost1);
                for (KeyFrame *k : free_kfs) {
                    const int c = ci[k];
                    std::fprintf(poses, "%.9f,%ld,%.9f,%d,%d", latest->t, k->id, k->t, counts[c], visual_ok ? 1 : 0);
                    write_pose(poses, get_cam(Pno.cams[c]).inv() * T_cb);
                    std::fputc('\n', poses);
                }
                const auto vb = vbi.find(latest);
                if (vb != vbi.end() && has_imu_fac.count(latest)) {
                    auto write_state = [&](const kern::KProblem &problem, const char *mode, bool ok) {
                        const double *x = problem.vbs[vb->second].x;
                        ok = ok && std::all_of(x, x + 9, [](double v) { return std::isfinite(v); });
                        std::fprintf(states, "%.9f,%ld,%.9f,%.9f,%s,%d", latest->t, latest->id,
                                     imu->recovery_since, imu->recovery_until, mode, ok ? 1 : 0);
                        write_pose(states, get_cam(problem.cams[ci[latest]]).inv() * T_cb);
                        for (int i = 0; i < 9; ++i) std::fprintf(states, ",%.9g", x[i]);
                        std::fputc('\n', states);
                    };
                    write_state(P, "live", !st.rejected);
                    kern::KProblem normal = P_imu_init;
                    const double acc_w = imu_noise_default().acc_w;
                    for (kern::KImu &f : normal.imus)
                        f.wa = 1.0 / (acc_w * std::sqrt(f.dt));
                    const kern::KResult rn = solve_shadow(normal);
                    const bool normal_ok = rn.usable && std::isfinite(rn.cost1) &&
                        std::all_of(free_kfs.begin(), free_kfs.end(), [&](KeyFrame *k) {
                            const SE3 T = get_cam(normal.cams[ci[k]]);
                            const double move = (T.center() - k->T_cw.center()).norm();
                            const double rot = Eigen::AngleAxisd(T.R * k->T_cw.R.transpose()).angle() * 180.0 / M_PI;
                            return T.t.allFinite() && move <= p.guard_move * std::max(1e-6, k->median_depth()) &&
                                   rot <= p.guard_rot_deg;
                        });
                    write_state(normal, "normal", normal_ok);
                }
                std::fflush(poses);
                std::fflush(states);
            }
        }
        if (!do_imu_shadow) return;
        std::vector<KeyFrame *> all_kfs(free_kfs);
        all_kfs.insert(all_kfs.end(), fixed_kfs.begin(), fixed_kfs.end());
        std::sort(all_kfs.begin(), all_kfs.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
        double l_all_pre = 0, l_all_imu = 0, l_all_no = 0;
        for (size_t i = 1; i < all_kfs.size(); i++) {
            l_all_pre += (wb_pre(all_kfs[i]) - wb_pre(all_kfs[i - 1])).norm();
            l_all_imu += (wb_imu(all_kfs[i]) - wb_imu(all_kfs[i - 1])).norm();
            l_all_no += (wb_no(all_kfs[i]) - wb_no(all_kfs[i - 1])).norm();
        }
        double l_free_pre = 0, l_free_imu = 0, l_free_no = 0;
        for (size_t i = 1; i < free_kfs.size(); i++) {
            l_free_pre += (wb_pre(free_kfs[i]) - wb_pre(free_kfs[i - 1])).norm();
            l_free_imu += (wb_imu(free_kfs[i]) - wb_imu(free_kfs[i - 1])).norm();
            l_free_no += (wb_no(free_kfs[i]) - wb_no(free_kfs[i - 1])).norm();
        }
        double max_dp = 0, sum_dp = 0, cur_dp = 0;
        KeyFrame *cur_kf = free_kfs.back();
        for (KeyFrame *k : free_kfs) {
            const double dp = (wb_imu(k) - wb_no(k)).norm() * 1e3;
            max_dp = std::max(max_dp, dp);
            sum_dp += dp;
            if (k == cur_kf) cur_dp = dp;
        }
        const double mean_dp = free_kfs.empty() ? 0.0 : sum_dp / (double)free_kfs.size();
        Vec3 cur_v_imu = cur_kf->v, cur_ba_imu = cur_kf->ba, cur_bg_imu = cur_kf->bg;
        auto it_cv = vbi.find(cur_kf);
        Vec3 cur_sig_ba = Vec3::Zero();
        double cur_sig_ba_norm = -1.0;
        if (it_cv != vbi.end()) {
            const auto &vb = P.vbs[it_cv->second];
            const double *d = vb.x;
            cur_v_imu = Vec3(d[0], d[1], d[2]);
            cur_ba_imu = Vec3(d[3], d[4], d[5]);
            cur_bg_imu = Vec3(d[6], d[7], d[8]);
            if (vb.has_sigma_ba) {
                cur_sig_ba = Vec3(vb.sigma_ba[0], vb.sigma_ba[1], vb.sigma_ba[2]);
                cur_sig_ba_norm = cur_sig_ba.norm();
            }
        }
        if (s_ba_fp) {
            std::fprintf(s_ba_fp,
                         "%d,%ld,%.6f,%d,%d,%d,%d,%d,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%.3f,%.3f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f\n",
                         s_ba_idx, cur_kf->id, cur_kf->t, st.n_free, st.n_fixed, st.n_imu, st.n_imu_gap, st.rejected ? 1 : 0,
                         rno.usable ? 1 : 0, l_all_pre, l_all_imu, l_all_no, l_free_pre, l_free_imu, l_free_no,
                         max_dp, mean_dp, cur_dp, cur_kf->v.norm(), cur_v_imu.norm(),
                         cur_ba_imu.x(), cur_ba_imu.y(), cur_ba_imu.z(), cur_bg_imu.x(), cur_bg_imu.y(), cur_bg_imu.z(),
                         cur_sig_ba.x(), cur_sig_ba.y(), cur_sig_ba.z(), cur_sig_ba_norm);
            std::fflush(s_ba_fp);
        }
        if (s_kf_fp) {
            for (KeyFrame *k : free_kfs) {
                KeyFrame *pk = nullptr;
                auto itp = imu_pred.find(k);
                if (itp != imu_pred.end()) pk = itp->second;
                const bool has_p = pk && ci.count(pk);
                const Vec3 ppre = wb_pre(k), pimu = wb_imu(k), pno = wb_no(k);
                const double spre = has_p ? (ppre - wb_pre(pk)).norm() : -1.0;
                const double simu = has_p ? (pimu - wb_imu(pk)).norm() : -1.0;
                const double sno = has_p ? (pno - wb_no(pk)).norm() : -1.0;
                Vec3 vi = k->v, bai = k->ba, sba = Vec3::Zero();
                double sba_n = -1.0;
                auto itv = vbi.find(k);
                if (itv != vbi.end()) {
                    const auto &vb = P.vbs[itv->second];
                    const double *d = vb.x;
                    vi = Vec3(d[0], d[1], d[2]);
                    bai = Vec3(d[3], d[4], d[5]);
                    if (vb.has_sigma_ba) {
                        sba = Vec3(vb.sigma_ba[0], vb.sigma_ba[1], vb.sigma_ba[2]);
                        sba_n = sba.norm();
                    }
                }
                std::fprintf(s_kf_fp,
                             "%d,%ld,%.6f,%ld,%.6f,%d,%ld,%.6f,%.4f,%d,"
                             "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                             "%.6f,%.6f,%.6f,"
                             "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
                             "%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,"
                             "%.6f,%.6f,%.6f,%.6f\n",
                             s_ba_idx, cur_kf->id, cur_kf->t, k->id, k->t, has_imu_fac.count(k) ? 1 : 0,
                             pk ? pk->id : -1L, pk ? pk->t : 0.0, pk ? (k->t - pk->t) : -1.0, k->imu_after_gap ? 1 : 0,
                             ppre.x(), ppre.y(), ppre.z(), pimu.x(), pimu.y(), pimu.z(), pno.x(), pno.y(), pno.z(),
                             spre, simu, sno,
                             k->v.x(), k->v.y(), k->v.z(), vi.x(), vi.y(), vi.z(),
                             k->ba.x(), k->ba.y(), k->ba.z(), bai.x(), bai.y(), bai.z(),
                             sba.x(), sba.y(), sba.z(), sba_n);
            }
            std::fflush(s_kf_fp);
        }
        ++s_ba_idx;
    };
    log_imu_shadows();
    if (holdout_kf) {
        double sum2 = 0.0;
        int good = 0;
        const SE3 pose = pose_of(holdout_kf);
        for (const auto &[idx, i] : held_out) {
            const Vec3 Xc = pose * point_of(i);
            const double error2 = !Xc.allFinite() || Xc.z() <= 0.0
                ? 2500.0 : (cam.project(Xc) - holdout_kf->f->kpu[idx]).squaredNorm();
            sum2 += std::isfinite(error2) ? std::min(error2, 2500.0) : 2500.0;
            good += std::isfinite(error2) && error2 <= 9.0;
        }
        std::fprintf(imu->recovery_holdout, "%.9f,%zu,%.6f,%d,%d,%zu,%d,%.9g,%.9g\n", holdout_kf->t, held_out.size(),
                     held_out.empty() ? -1.0 : std::sqrt(sum2 / held_out.size()), good, st.rejected ? 1 : 0,
                     P.imus.size(), recovery_boundary, imu->noise.acc_w, imu->bnd_wa_k);
    }
    if (st.rejected) return st;
    {
        std::vector<KeyFrame *> all(free_kfs);
        all.insert(all.end(), fixed_kfs.begin(), fixed_kfs.end());
        std::sort(all.begin(), all.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
        double l0 = 0, l1 = 0;
        for (size_t i = 1; i < all.size(); i++) {
            l0 += (all[i]->T_cw.center() - all[i - 1]->T_cw.center()).norm();
            l1 += (pose_of(all[i]).center() - pose_of(all[i - 1]).center()).norm();
        }
        st.scale_ratio = l0 > 0 ? l1 / l0 : 1.0;
    }
    for (auto &kv : ci)
        if (is_free[kv.first]) kv.first->T_cw = pose_of(kv.first);
    for (auto &kv : vbi)
        if (is_free[kv.first] && P.vbs[kv.second].free) {
            const auto &vb = P.vbs[kv.second];
            const double *d = vb.x;
            if (!std::all_of(d, d + 9, [](double v) { return std::isfinite(v); })) continue;
            kv.first->v = Vec3(d[0], d[1], d[2]), kv.first->ba = Vec3(d[3], d[4], d[5]), kv.first->bg = Vec3(d[6], d[7], d[8]);
            if (do_imu_shadow && vb.has_sigma_ba) {
                kv.first->ba_sigma = Vec3(vb.sigma_ba[0], vb.sigma_ba[1], vb.sigma_ba[2]);
                kv.first->has_ba_sigma = true;
            }
        }
    st.ba_std = free_ba_std(free_kfs);
    for (size_t i = 0; i < pts.size(); i++) {
        if (kidx[i] < 0) continue;
        const Vec3 Xn = point_of(i);
        if (Xn.allFinite()) pts[i]->X = Xn;
    }
    for (size_t j = 0; j < obs.size(); j++) {
        if (obs_right[j]) continue;  // a right outlier keeps the left observation
        if (!out[j]) {
            const Vec3 Xc = obs[j].k->T_cw * obs[j].p->X;
            const int oc = obs[j].k->f->kps[obs[j].idx].octave;
            out[j] = Xc.z() <= 0 ||
                     visual_chi2(cam, obs[j].k->f->kpu[obs[j].idx], Xc, 1.0 / pyr.s[oc]) > p.outlier_px * p.outlier_px;
        }
        if (out[j] && !obs[j].p->bad) {
            map.erase_obs(obs[j].p, obs[j].k);
            st.n_outliers++;
        }
    }
    for (auto &po : pre_out)
        if (!po.first->bad && po.first->obs.count(po.second)) {
            map.erase_obs(po.first, po.second);
            st.n_outliers++;
        }
    for (size_t i = 0; i < pts.size(); i++) {
        MapPoint *mp = pts[i];
        if (mp->bad) continue;
        if (p.cull_sigma > 0.0 && kidx[i] >= 0 && P.pts[kidx[i]].sigma > p.cull_sigma && (int)mp->obs.size() <= 3) {
            map.set_bad(mp);
            continue;
        }
        map.update_normal_depth(mp, pyr);
    }
    return st;
}

}  // namespace

void set_pose_kernel(const std::string &k) { g_pose_kernel = kernel_code(k); }
void set_stereo(bool on, const SE3 &T_rl) { g_stereo = on, g_T_rl = T_rl; }
void set_stereo_ba_max_depth(double max_z) { g_stereo_ba_max_z = max_z > 0.0 ? max_z : 0.0; }
void set_stereo_ba_weight_depth(double w_z) { g_stereo_ba_weight_z = w_z > 0.0 ? w_z : 0.0; }
void set_kb4_radial_weight(int mode) { g_kb4_radial_weight = mode; }

static int optimize_pose_kern(Frame &f, const PinholeCamera &cam, const Pyramid &pyr, double huber2, const PosePrior *prior, int passes)
{
    std::vector<int> idx;
    int n3d = 0;
    for (int i = 0; i < (int)f.mps.size(); i++)
        if (f.mps[i] && !f.mps[i]->bad) {
            idx.push_back(i);
            if (!f.mps[i]->bearing_only) n3d++;
        }
    if (n3d < 3) return 0;
    kern::KPoseProblem P;
    P.fx = cam.fx, P.fy = cam.fy, P.cx = cam.cx, P.cy = cam.cy, P.huber = std::sqrt(huber2);
    P.spherical = cam.spherical_residual();
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) P.R[3 * r + c] = f.T_cw.R(r, c);
        P.t[r] = f.T_cw.t[r];
    }
    for (int i : idx) {
        kern::KPoseObs o;
        const Vec3 &X = f.mps[i]->X;
        o.X[0] = X.x(), o.X[1] = X.y(), o.X[2] = X.z();
        o.u = f.f->kpu[i].x(), o.v = f.f->kpu[i].y();
        const double rw = g_kb4_radial_weight >= 2 ? kb4_radial_weight(cam, f.f->kpu[i]) : 1.0;
        o.inv_s = rw / pyr.s[f.f->kps[i].octave];
        o.bearing_only = f.mps[i]->bearing_only;
        P.obs.push_back(o);
    }
    std::vector<int> ridx;  // stereo right observations after the left ones
    if (g_stereo && !f.f->depth.empty()) {
        put_mat(g_T_rl.R, P.R_rl);
        for (int k = 0; k < 3; k++) P.t_rl[k] = g_T_rl.t[k];
        for (int i : idx) {
            if (f.mps[i]->bearing_only || !f.f->has_depth(i)) continue;
            if (g_stereo_ba_max_z > 0.0 && f.f->depth[i] > g_stereo_ba_max_z) continue;
            kern::KPoseObs o;
            const Vec3 &X = f.mps[i]->X;
            o.X[0] = X.x(), o.X[1] = X.y(), o.X[2] = X.z();
            const double z_r = f.f->depth[i];
            const double zw = (g_stereo_ba_weight_z > 0.0 && z_r > g_stereo_ba_weight_z) ? (g_stereo_ba_weight_z / z_r) : 1.0;
            const double rw_r = g_kb4_radial_weight >= 2 ? kb4_radial_weight(cam, f.f->kpr[i]) : 1.0;
            const double scale = pyr.s[f.f->kps[i].octave];
            o.u = f.f->kpr[i].x(), o.v = f.f->kpr[i].y();
            o.inv_s = f.f->depth_sigma.empty() ? zw * rw_r / scale : depth_inv_s(cam, *f.f, i, scale);
            o.right = true;
            P.obs.push_back(o);
            ridx.push_back(i);
        }
    }
    if (prior) {
        put_mat(prior->T_cw.R, P.prior.R);
        const Vec3 c = prior->T_cw.center();
        for (int k = 0; k < 3; k++) P.prior.c[k] = c[k];
        P.prior.wr = 1.0 / prior->sigma_r, P.prior.wp = 1.0 / prior->sigma_p;
    }
    kern::KOptions ko;
    ko.max_iters = 10;
    std::vector<char> outl(f.mps.size(), 0);
    int inliers = 0;
    KernelStats &ks = kernel_stats();
    SE3 T = f.T_cw;
    const int np = std::max(1, passes);
    for (int pass = 0; pass < np; pass++) {
        int n = 0;
        for (size_t j = 0; j < idx.size(); j++) P.obs[j].active = !outl[idx[j]], n += !outl[idx[j]];
        for (size_t j = 0; j < ridx.size(); j++) P.obs[idx.size() + j].active = !outl[ridx[j]];
        if (n < 3) break;
        const kern::KResult r = kern_pose(g_pose_kernel, P, ko);
        ks.pose_iters += r.iterations;
        ks.pose_calls++;
        for (int a = 0; a < 3; a++) {
            for (int c = 0; c < 3; c++) T.R(a, c) = P.R[3 * a + c];
            T.t[a] = P.t[a];
        }
        T.orthonormalize();
        inliers = 0;
        for (int i : idx) {
            const Vec3 Xc = f.mps[i]->bearing_only ? Vec3(T.R * f.mps[i]->X) : (T * f.mps[i]->X);
            const int oc = f.f->kps[i].octave;
            const double chi2 = Xc.z() <= 0 ? 1e9 : visual_chi2(cam, f.f->kpu[i], Xc, 1.0 / pyr.s[oc]);
            outl[i] = chi2 > huber2;
            inliers += !outl[i];
        }
    }
    f.T_cw = T;
    for (int i : idx) f.outlier[i] = outl[i];
    return inliers;
}

int optimize_pose(Frame &f, const PinholeCamera &cam, const Pyramid &pyr, double huber2, const PosePrior *prior, int passes)
{
    if (g_pose_kernel != 0) return optimize_pose_kern(f, cam, pyr, huber2, prior, passes);
    PoseBlock pb;
    pb.set(f.T_cw);
    ceres::Problem::Options po;
    po.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    po.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    PoseManifold pman;
    ceres::HuberLoss loss(std::sqrt(huber2));
    int inliers = 0;
    std::vector<int> idx;
    int n3d = 0;
    for (int i = 0; i < (int)f.mps.size(); i++)
        if (f.mps[i] && !f.mps[i]->bad) {
            idx.push_back(i);
            if (!f.mps[i]->bearing_only) n3d++;
        }
    if (n3d < 3) return 0;
    std::vector<char> outl(f.mps.size(), 0);
    const int np = std::max(1, passes);
    for (int pass = 0; pass < np; pass++) {
        ceres::Problem prob(po);
        prob.AddParameterBlock(pb.x, 7, &pman);
        int n = 0;
        for (int i : idx) {
            if (outl[i]) continue;
            const int oc = f.f->kps[i].octave;
            const double rw = g_kb4_radial_weight >= 2 ? kb4_radial_weight(cam, f.f->kpu[i]) : 1.0;
            if (f.mps[i]->bearing_only)
                prob.AddResidualBlock(new ReprojBearingOnly(Proj(f.f->kpu[i], rw / pyr.s[oc], cam), f.mps[i]->X), &loss, pb.x);
            else
                prob.AddResidualBlock(new ReprojFixedPoint(Proj(f.f->kpu[i], rw / pyr.s[oc], cam), f.mps[i]->X), &loss, pb.x);
            if (!f.mps[i]->bearing_only && has_hw_right(*f.f, i)) {
                const Proj proj(f.f->kpr[i], depth_inv_s(cam, *f.f, i, pyr.s[oc]), cam, g_T_rl.t.x());
                prob.AddResidualBlock(new ReprojFixedPoint(proj, f.mps[i]->X), &loss, pb.x);
            }
            n++;
        }
        if (n < 3) break;
        if (prior) prob.AddResidualBlock(new PosePriorCost(prior->T_cw, prior->sigma_r, prior->sigma_p), nullptr, pb.x);
        ceres::Solver::Summary sum;
        ceres::Solve(solver_options(10, false), &prob, &sum);
        // classify all (an outlier of pass 1 may come back)
        const SE3 T = pb.get();
        inliers = 0;
        for (int i : idx) {
            const Vec3 Xc = f.mps[i]->bearing_only ? Vec3(T.R * f.mps[i]->X) : (T * f.mps[i]->X);
            const int oc = f.f->kps[i].octave;
            const double chi2 = Xc.z() <= 0 ? 1e9 : visual_chi2(cam, f.f->kpu[i], Xc, 1.0 / pyr.s[oc]);
            outl[i] = chi2 > huber2;
            inliers += !outl[i];
        }
    }
    f.T_cw = pb.get();
    for (int i : idx) f.outlier[i] = outl[i];
    return inliers;
}

bool compute_pose_cov(const Frame &f, const PinholeCamera &cam, const Pyramid &pyr, const PosePrior *prior, Mat6 *cov_wb)
{
    if (!cov_wb) return false;
    const Mat3 &R = f.T_cw.R;
    const Vec3 &t = f.T_cw.t;
    Mat6 H = Mat6::Zero();
    double chi2 = 0.0;
    int n_inl = 0;
    for (int i = 0; i < (int)f.mps.size(); i++) {
        if (!f.mps[i] || f.mps[i]->bad || f.outlier[i]) continue;
        const Vec3 &Xw = f.mps[i]->X;
        const bool is_bo = f.mps[i]->bearing_only;
        const Vec3 Xc = is_bo ? Vec3(R * Xw) : Vec3(R * Xw + t);
        if (Xc.z() < 1e-6) continue;
        const int oc = f.f->kps[i].octave;
        const Proj proj(f.f->kpu[i], 1.0 / pyr.s[oc], cam);
        double r[2];
        Eigen::Matrix<double, 2, 3> Jp;
        proj.eval(Xc, r, &Jp);
        Eigen::Matrix<double, 2, 6> J;
        if (is_bo) J.leftCols<3>().setZero();
        else J.leftCols<3>() = Jp;
        J.rightCols<3>() = -Jp * R * skew(Xw);
        H.noalias() += J.transpose() * J;
        chi2 += r[0] * r[0] + r[1] * r[1];
        n_inl++;
    }
    if (prior && prior->sigma_r > 0 && prior->sigma_p > 0) {
        const double w_r = 1.0 / (prior->sigma_r * prior->sigma_r);
        const double w_p = 1.0 / (prior->sigma_p * prior->sigma_p);
        H.bottomRightCorner<3, 3>().diagonal().array() += w_r;
        const Vec3 p_wc = -R.transpose() * t;
        Eigen::Matrix<double, 3, 6> Jc;
        Jc.leftCols<3>() = -R.transpose();
        Jc.rightCols<3>() = skew(p_wc);
        H.noalias() += w_p * (Jc.transpose() * Jc);
    }
    if (n_inl < 6) return false;
    Eigen::LDLT<Mat6> ldlt(H);
    if (ldlt.info() != Eigen::Success) return false;
    const Vec3 d = ldlt.vectorD().head<3>();
    if ((ldlt.vectorD().array() <= 1e-12).any() || !d.allFinite()) return false;
    const Mat6 cov_cw = ldlt.solve(Mat6::Identity());
    if (!cov_cw.allFinite()) return false;
    const double s2 = std::max(1.0, chi2 / std::max(1, 2 * n_inl - 6));
    const SE3 T_wb = f.T_cw.inv() * cam.T_bc.inv();
    Mat6 A = Mat6::Zero();
    A.topLeftCorner<3, 3>() = -R.transpose();
    A.topRightCorner<3, 3>() = skew(T_wb.t);
    A.bottomRightCorner<3, 3>() = -Mat3::Identity();
    *cov_wb = s2 * (A * cov_cw * A.transpose());
    return cov_wb->allFinite() && (cov_wb->diagonal().array() >= 0.0).all();
}

double pose_cov_gain(const Frame &f, const PinholeCamera &cam, const Pyramid &pyr,
                     const std::vector<int> &extra_kps, double d_med)
{
    if (!f.f || extra_kps.empty() || !(d_med > 0.05)) return 1.0;
    const Mat3 &R = f.T_cw.R;
    const Vec3 &t = f.T_cw.t;
    Mat6 H_cur = Mat6::Zero();
    int n_inl = 0;
    for (int i = 0; i < (int)f.mps.size(); i++) {
        if (!f.mps[i] || f.mps[i]->bad || f.outlier[i]) continue;
        const Vec3 &Xw = f.mps[i]->X;
        const bool is_bo = f.mps[i]->bearing_only;
        const Vec3 Xc = is_bo ? Vec3(R * Xw) : Vec3(R * Xw + t);
        if (Xc.z() < 1e-6) continue;
        const int oc = f.f->kps[i].octave;
        const Proj proj(f.f->kpu[i], 1.0 / pyr.s[oc], cam);
        double r[2];
        Eigen::Matrix<double, 2, 3> Jp;
        proj.eval(Xc, r, &Jp);
        Eigen::Matrix<double, 2, 6> J;
        // Camera-frame tangent: dXc = dt_c - skew(Xc) * dtheta_c
        if (is_bo) J.leftCols<3>().setZero();
        else J.leftCols<3>() = Jp;
        J.rightCols<3>() = -Jp * skew(Xc);
        H_cur.noalias() += J.transpose() * J;
        n_inl++;
    }
    if (n_inl < 6) return 1e9;
    Mat6 H_pot = H_cur;
    int n_add = 0;
    for (int j : extra_kps) {
        if (j < 0 || j >= (int)f.f->kpu.size()) continue;
        const Vec2 m = cam.normalize(f.f->kpu[j]);
        const Vec3 Xc = Vec3(m.x(), m.y(), 1.0).normalized() * d_med;
        if (Xc.z() < 1e-6) continue;
        const int oc = f.f->kps[j].octave;
        const Proj proj(f.f->kpu[j], 1.0 / pyr.s[oc], cam);
        double r[2];
        Eigen::Matrix<double, 2, 3> Jp;
        proj.eval(Xc, r, &Jp);
        Eigen::Matrix<double, 2, 6> J;
        J.leftCols<3>() = Jp;
        J.rightCols<3>() = -Jp * skew(Xc);
        H_pot.noalias() += J.transpose() * J;
        n_add++;
    }
    if (n_add == 0) return 1.0;
    const Mat6 reg = Mat6::Identity() * 1e-9;
    Eigen::LDLT<Mat6> ldlt_c(H_cur + reg), ldlt_p(H_pot + reg);
    if (ldlt_c.info() != Eigen::Success || ldlt_p.info() != Eigen::Success) return 1.0;
    const Mat6 cov_c = ldlt_c.solve(Mat6::Identity());
    const Mat6 cov_p = ldlt_p.solve(Mat6::Identity());
    if (!cov_c.allFinite() || !cov_p.allFinite()) return 1.0;
    Eigen::SelfAdjointEigenSolver<Mat3> ep_c(cov_c.topLeftCorner<3, 3>(), Eigen::EigenvaluesOnly);
    Eigen::SelfAdjointEigenSolver<Mat3> ep_p(cov_p.topLeftCorner<3, 3>(), Eigen::EigenvaluesOnly);
    Eigen::SelfAdjointEigenSolver<Mat3> er_c(cov_c.bottomRightCorner<3, 3>(), Eigen::EigenvaluesOnly);
    Eigen::SelfAdjointEigenSolver<Mat3> er_p(cov_p.bottomRightCorner<3, 3>(), Eigen::EigenvaluesOnly);
    if (ep_c.info() != Eigen::Success || ep_p.info() != Eigen::Success ||
        er_c.info() != Eigen::Success || er_p.info() != Eigen::Success) return 1.0;
    const double lp_c = ep_c.eigenvalues().maxCoeff(), lp_p = ep_p.eigenvalues().maxCoeff();
    const double lr_c = er_c.eigenvalues().maxCoeff(), lr_p = er_p.eigenvalues().maxCoeff();
    const double gp = (lp_c > 0.0 && lp_p > 0.0) ? std::sqrt(lp_c / lp_p) : 1.0;
    const double gr = (lr_c > 0.0 && lr_p > 0.0) ? std::sqrt(lr_c / lr_p) : 1.0;
    const double g = std::max(gp, gr);
    return std::isfinite(g) ? g : 1.0;
}

BaStats local_ba(Map &map, KeyFrame *kf, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p, const ImuBa *imu)
{
    std::vector<KeyFrame *> free_kfs;
    IdMap<KeyFrame, char> imu_scope;
    const bool use_tscope = imu && imu->temporal_kfs > 0 && kf->has_imu && !imu->chain.empty();
    if (use_tscope) {
        std::vector<KeyFrame *> t_chain;
        t_chain.push_back(kf);
        const int cap_t = std::min(imu->temporal_kfs, p.max_free + 1);
        auto it_kf = std::find(imu->chain.begin(), imu->chain.end(), kf);
        if (it_kf != imu->chain.end()) {
            size_t idx = (size_t)(it_kf - imu->chain.begin());
            while ((int)t_chain.size() < cap_t && idx > 0) {
                KeyFrame *cur = imu->chain[idx];
                if (!cur || cur->bad || !cur->has_imu || cur->imu_break) break;
                size_t pidx = idx - 1;
                while (pidx > 0 && imu->chain[pidx]->bad) pidx--;
                KeyFrame *prev = imu->chain[pidx];
                if (!prev || prev->bad || !prev->has_imu) break;
                if (cur->t - prev->t > imu->max_dt) break;
                t_chain.push_back(prev);
                idx = pidx;
                if (pidx == 0) break;
            }
        }
        for (KeyFrame *k : t_chain) imu_scope[k] = 1;
        if (imu->temporal_mode == 1) {
            // Pure temporal free window (ORB-SLAM3 style): non-temporal covisible KFs become fixed visual constraints
            free_kfs = t_chain;
        } else if (imu->temporal_mode == 2) {
            // Legacy free window (best_covis) with IMU factors strictly scoped to t_chain
            free_kfs.push_back(kf);
            for (auto *k : kf->best_covis(p.max_free))
                if (!k->bad) free_kfs.push_back(k);
        } else {
            // Hybrid free window (mode 0 / mode 3): guarantee t_chain slots, fill remaining budget with best_covis
            // (mode 0 scopes IMU factors strictly to t_chain; mode 3 keeps all valid short IMU factors for scale anchoring)
            free_kfs = t_chain;
            IdMap<KeyFrame, char> in_free;
            for (KeyFrame *k : free_kfs) in_free[k] = 1;
            const int total_cap = p.max_free + 1;
            for (auto *k : kf->best_covis(p.max_free)) {
                if ((int)free_kfs.size() >= total_cap) break;
                if (!k->bad && !in_free.count(k)) {
                    free_kfs.push_back(k);
                    in_free[k] = 1;
                }
            }
        }
    } else {
        free_kfs.push_back(kf);
        for (auto *k : kf->best_covis(p.max_free))
            if (!k->bad) free_kfs.push_back(k);
    }
    for (auto *k : free_kfs) k->local_ba_for = kf->id;
    std::vector<MapPoint *> pts;
    for (auto *k : free_kfs)
        for (auto *mp : k->mps)
            if (mp && !mp->bad && mp->track_frame != -1000 - kf->id) {
                mp->track_frame = -1000 - kf->id;  // dedupe marker (tracking uses ids >= 0)
                pts.push_back(mp);
            }
    std::sort(pts.begin(), pts.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });
    if (p.max_pts > 0 && (int)pts.size() > p.max_pts) {
        std::vector<std::pair<int, MapPoint *>> ranked;
        ranked.reserve(pts.size());
        for (MapPoint *mp : pts) {
            int fobs = 0;
            bool in_cur = false;
            for (const auto &o : mp->obs) {
                if (o.first == kf) in_cur = true;
                if (o.first->local_ba_for == kf->id) fobs++;
            }
            // M7-4: prioritize points observed by the newest KF so capping never starves fresh tracks
            ranked.push_back({(in_cur ? 1000000 : 0) + fobs * 1000 + (int)mp->obs.size(), mp});
        }
        std::partial_sort(ranked.begin(), ranked.begin() + p.max_pts, ranked.end(), [](const auto &a, const auto &b) {
            return a.first != b.first ? a.first > b.first : a.second->id > b.second->id;
        });
        pts.resize(p.max_pts);
        for (int i = 0; i < p.max_pts; i++) pts[i] = ranked[i].second;
        std::sort(pts.begin(), pts.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });
    } else if (p.max_pts_grid > 0 && (int)pts.size() > p.max_pts_grid) {
        // M7-11b: spatially balanced 8x6 grid selection in the newest KF + round-robin fill,
        // preventing points from clustering on one wall in difficult sequences (e.g. V1_03).
        constexpr int GX = 8, GY = 6, NC = GX * GY;
        std::vector<std::vector<std::pair<int, MapPoint *>>> cells(NC + 1);  // cell NC = not in cur KF
        double gx0 = 0.0, gy0 = 0.0;
        double w = std::max(1.0, (double)cam.width), h = std::max(1.0, (double)cam.height);
        if (p.grid_valid_roi && cam.valid_radius_px() > 0.0) {
            const double r = cam.valid_radius_px();
            gx0 = std::max(0.0, cam.cx - r), gy0 = std::max(0.0, cam.cy - r);
            const double gx1 = std::min((double)cam.width, cam.cx + r);
            const double gy1 = std::min((double)cam.height, cam.cy + r);
            w = std::max(1.0, gx1 - gx0), h = std::max(1.0, gy1 - gy0);
        }
        for (MapPoint *mp : pts) {
            int fobs = 0;
            for (const auto &o : mp->obs)
                if (o.first->local_ba_for == kf->id) fobs++;
            const int score = fobs * 1000 + (int)mp->obs.size();
            auto it = mp->obs.find(kf);
            if (it != mp->obs.end() && kf->f && it->second < (int)kf->f->kps.size()) {
                const auto &pt = kf->f->kps[it->second].pt;
                const int cx = std::max(0, std::min(GX - 1, (int)((pt.x - gx0) * GX / w)));
                const int cy = std::max(0, std::min(GY - 1, (int)((pt.y - gy0) * GY / h)));
                cells[cy * GX + cx].push_back({score, mp});
            } else {
                cells[NC].push_back({score, mp});
            }
        }
        for (auto &c : cells)
            std::sort(c.begin(), c.end(), [](const auto &a, const auto &b) {
                return a.first != b.first ? a.first > b.first : a.second->id > b.second->id;
            });
        if (p.grid_depth_bal) {
            const double d_med = kf->median_depth();
            const double z_near = 0.5 * d_med, z_far = 1.8 * d_med;
            for (int ci = 0; ci < NC; ci++) {
                if (cells[ci].size() <= 1) continue;
                std::vector<std::pair<int, MapPoint *>> mid, far, near;
                for (const auto &e : cells[ci]) {
                    MapPoint *mp = e.second;
                    if (mp->bearing_only) {
                        far.push_back(e);
                    } else {
                        const double z = (kf->T_cw * mp->X).z();
                        if (z > z_far) far.push_back(e);
                        else if (z < z_near) near.push_back(e);
                        else mid.push_back(e);
                    }
                }
                std::vector<std::pair<int, MapPoint *>> reord;
                reord.reserve(cells[ci].size());
                const size_t n_mf = std::max(mid.size(), far.size());
                for (size_t k = 0; k < n_mf; k++) {
                    if (k < mid.size()) reord.push_back(mid[k]);
                    if (k < far.size()) reord.push_back(far[k]);
                }
                for (const auto &e : near) reord.push_back(e);
                cells[ci] = std::move(reord);
            }
        }
        std::vector<MapPoint *> sel;
        sel.reserve((size_t)p.max_pts_grid);
        // Reserve ~65% of budget for spatially uniform cur-KF cells (round-robin), rest for best covis points
        const int cur_budget = (p.max_pts_grid * 2) / 3;
        std::vector<size_t> pos(NC + 1, 0);
        while ((int)sel.size() < cur_budget) {
            bool any = false;
            for (int ci = 0; ci < NC && (int)sel.size() < cur_budget; ci++) {
                if (pos[ci] < cells[ci].size()) {
                    sel.push_back(cells[ci][pos[ci]++].second);
                    any = true;
                }
            }
            if (!any) break;
        }
        // Fill remaining budget from non-cur-KF covis points first, then any leftover cur-KF cells
        while ((int)sel.size() < p.max_pts_grid && pos[NC] < cells[NC].size())
            sel.push_back(cells[NC][pos[NC]++].second);
        while ((int)sel.size() < p.max_pts_grid) {
            bool any = false;
            for (int ci = 0; ci < NC && (int)sel.size() < p.max_pts_grid; ci++) {
                if (pos[ci] < cells[ci].size()) {
                    sel.push_back(cells[ci][pos[ci]++].second);
                    any = true;
                }
            }
            if (!any) break;
        }
        pts = std::move(sel);
        std::sort(pts.begin(), pts.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });
    }
    // fixed ring: other keyframes observing local points, by shared count
    std::vector<int> shared_cnt;
    std::vector<KeyFrame *> shared_kfs;
    for (auto *mp : pts)
        for (auto &o : mp->obs)
            if (o.first->local_ba_for != kf->id && !o.first->bad) {
                const size_t id = (size_t)o.first->id;
                if (id >= shared_cnt.size()) shared_cnt.resize(id + 64, 0);
                if (shared_cnt[id]++ == 0) shared_kfs.push_back(o.first);
            }
    std::vector<std::pair<int, KeyFrame *>> ring;
    ring.reserve(shared_kfs.size());
    for (KeyFrame *sk : shared_kfs) ring.push_back({-shared_cnt[(size_t)sk->id], sk});
    std::sort(ring.begin(), ring.end(), [](const auto &a, const auto &b) { return a.first != b.first ? a.first < b.first : a.second->id < b.second->id; });
    std::vector<KeyFrame *> fixed_kfs;
    const int fixed_cap = (imu && imu->max_fixed >= 0) ? imu->max_fixed : p.max_fixed;
    if (imu && imu->max_fixed == 1 && !imu->chain.empty()) {
        // Pick the IMU predecessor of the oldest free KF as the single 6-DoF gauge anchor,
        // so run_ba does not add a second fixed pose and visual scale is not locked.
        KeyFrame *oldest = *std::min_element(free_kfs.begin(), free_kfs.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
        KeyFrame *pred = nullptr;
        for (size_t i = 1; i < imu->chain.size(); i++)
            if (imu->chain[i] == oldest) {
                pred = imu->chain[i - 1];
                break;
            }
        if (pred && !pred->bad && pred->local_ba_for != kf->id) fixed_kfs.push_back(pred);
    }
    for (size_t i = 0; i < ring.size() && (int)fixed_kfs.size() < fixed_cap; i++)
        if (std::find(fixed_kfs.begin(), fixed_kfs.end(), ring[i].second) == fixed_kfs.end())
            fixed_kfs.push_back(ring[i].second);
    // monocular gauge: with fewer than two fixed keyframes (or 1 when IMU sets scale) also fix the oldest free one
    const size_t min_fixed = (imu && imu->max_fixed >= 0) ? 1 : 2;
    if (fixed_kfs.size() < min_fixed && free_kfs.size() > 1) {
        auto it = std::min_element(free_kfs.begin(), free_kfs.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
        if (fixed_kfs.empty() || (*it)->id < kf->id) {
            fixed_kfs.push_back(*it);
            free_kfs.erase(it);
        }
    }
    std::sort(free_kfs.begin(), free_kfs.end(), [](KeyFrame *a, KeyFrame *b) { return a->id < b->id; });
    const bool use_imu_mask = use_tscope && imu->temporal_mode != 3;
    return run_ba(map, free_kfs, fixed_kfs, pts, cam, pyr, p, p.iters1, p.iters2, imu, use_imu_mask ? &imu_scope : nullptr);
}

BaStats global_ba(Map &map, const std::vector<KeyFrame *> &kfs, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p,
                  int iters)
{
    std::vector<KeyFrame *> free_kfs(kfs.begin() + 1, kfs.end()), fixed_kfs = {kfs.front()};
    std::vector<MapPoint *> pts = map.points();
    BaParams q = p;
    q.point = "xyz";
    return run_ba(map, free_kfs, fixed_kfs, pts, cam, pyr, q, iters, iters);
}

BaStats solve_snapshot_gba(GbaSnapshot *snap, const PinholeCamera &cam, double huber2, int max_iters,
                           double prior_r_deg, double prior_p_m, const std::string &kernel, int cam_dof)
{
    BaStats st;
    if (!snap || snap->kfs.size() < 3 || snap->pts.empty() || snap->obs.empty()) {
        st.rejected = true;
        st.reject_reason = "empty snapshot";
        return st;
    }

    const size_t nk = snap->kfs.size();
    const size_t np = snap->pts.size();

    if (kernel == "f32" || kernel == "f64") {
        kern::KGbaProblem P;
        P.fx = cam.fx;
        P.fy = cam.fy;
        P.cx = cam.cx;
        P.cy = cam.cy;
        P.huber = std::sqrt(huber2);
        P.spherical = cam.spherical_residual();
        if (prior_r_deg > 0.0 && prior_p_m > 0.0) {
            P.prior_wr = 1.0 / (prior_r_deg * M_PI / 180.0);
            P.prior_wp = 1.0 / prior_p_m;
        }
        P.cams.resize(nk);
        int n_free = 0, n_fixed = 0;
        for (size_t i = 0; i < nk; i++) {
            auto &c = P.cams[i];
            const SE3 &T = snap->kfs[i].T_cw;
            put_mat(T.R, c.R);
            put_mat(T.R, c.Rp);
            const Vec3 cp = T.center();
            for (int k = 0; k < 3; k++) {
                c.t[k] = T.t[k];
                c.cp[k] = cp[k];
            }
            c.fixed = snap->kfs[i].fixed ? 1 : 0;
            if (c.fixed) n_fixed++;
            else n_free++;
        }
        P.pts.resize(np);
        for (size_t i = 0; i < np; i++) {
            for (int k = 0; k < 3; k++) P.pts[i].X[k] = snap->pts[i].X[k];
        }
        P.obs.reserve(snap->obs.size());
        for (const auto &o : snap->obs) {
            if (o.kf_idx < 0 || o.kf_idx >= (int)nk || o.pt_idx < 0 || o.pt_idx >= (int)np) continue;
            const Vec3 Xc = snap->kfs[o.kf_idx].T_cw * snap->pts[o.pt_idx].X;
            if (Xc.z() < 1e-4) continue;
            kern::KGbaObs ko;
            ko.cam = o.kf_idx;
            ko.pt = o.pt_idx;
            ko.u = o.uv.x();
            ko.v = o.uv.y();
            ko.inv_s = o.inv_s;
            P.obs.push_back(ko);
        }
        if ((int)P.obs.size() < 30) {
            st.rejected = true;
            st.reject_reason = "too few valid obs";
            return st;
        }
        kern::KGbaOptions ko;
        ko.max_iters = std::max(1, max_iters);
        ko.cam_dof = (cam_dof == 4) ? 4 : 6;
        const kern::KGbaResult r = (kernel == "f64") ? kern::gba_solve<double>(P, ko) : kern::gba_solve<float>(P, ko);
        st.n_free = n_free;
        st.n_fixed = n_fixed;
        st.n_points = (int)np;
        st.n_obs = (int)P.obs.size();
        st.cost0 = r.cost0;
        st.cost1 = r.cost1;
        if (!std::isfinite(st.cost0) || !std::isfinite(st.cost1) || !r.usable || st.cost1 > st.cost0 * 1.05) {
            char b[160];
            std::snprintf(b, sizeof b, "own gba unusable (%.3g -> %.3g, %s)", st.cost0, st.cost1, r.message);
            st.rejected = true;
            st.reject_reason = b;
            return st;
        }
        double l0 = 0.0, l1 = 0.0;
        std::vector<SE3> new_poses(nk);
        for (size_t i = 0; i < nk; i++) {
            SE3 T;
            for (int rr = 0; rr < 3; rr++) {
                for (int cc = 0; cc < 3; cc++) T.R(rr, cc) = P.cams[i].R[3 * rr + cc];
                T.t[rr] = P.cams[i].t[rr];
            }
            T.orthonormalize();
            if (!T.t.allFinite() || !T.R.allFinite()) {
                st.rejected = true;
                st.reject_reason = "non-finite pose";
                return st;
            }
            new_poses[i] = T;
            if (i > 0) {
                l0 += (snap->kfs[i].T_cw.center() - snap->kfs[i - 1].T_cw.center()).norm();
                l1 += (new_poses[i].center() - new_poses[i - 1].center()).norm();
            }
        }
        st.scale_ratio = l0 > 1e-6 ? l1 / l0 : 1.0;
        if (st.scale_ratio < 0.85 || st.scale_ratio > 1.15) {
            char b[120];
            std::snprintf(b, sizeof b, "scale ratio %.3f out of [0.85, 1.15]", st.scale_ratio);
            st.rejected = true;
            st.reject_reason = b;
            return st;
        }
        for (size_t i = 0; i < nk; i++) snap->kfs[i].T_cw = new_poses[i];
        for (size_t i = 0; i < np; i++) {
            const Vec3 Xn(P.pts[i].X[0], P.pts[i].X[1], P.pts[i].X[2]);
            if (Xn.allFinite()) snap->pts[i].X = Xn;
        }
        return st;
    }

    std::vector<ba::PoseBlock> poses(nk);
    std::vector<Vec3> Xs(np);
    for (size_t i = 0; i < nk; i++) poses[i].set(snap->kfs[i].T_cw);
    for (size_t i = 0; i < np; i++) Xs[i] = snap->pts[i].X;

    ceres::Problem prob;
    auto *manifold = new ba::PoseManifold();
    int n_free = 0, n_fixed = 0;
    for (size_t i = 0; i < nk; i++) {
        prob.AddParameterBlock(poses[i].x, 7, manifold);
        if (snap->kfs[i].fixed) {
            prob.SetParameterBlockConstant(poses[i].x);
            n_fixed++;
        } else {
            n_free++;
        }
    }
    if (n_free == 0) {
        st.rejected = true;
        st.reject_reason = "no free kfs";
        return st;
    }

    const double huber = std::sqrt(huber2);
    int n_obs = 0;
    for (const auto &o : snap->obs) {
        if (o.kf_idx < 0 || o.kf_idx >= (int)nk || o.pt_idx < 0 || o.pt_idx >= (int)np) continue;
        const Vec3 Xc = snap->kfs[o.kf_idx].T_cw * Xs[o.pt_idx];
        if (Xc.z() < 1e-4) continue;
        prob.AddResidualBlock(new ba::ReprojXYZ(ba::Proj(o.uv, o.inv_s, cam)),
                              new ceres::HuberLoss(huber), poses[o.kf_idx].x, Xs[o.pt_idx].data());
        n_obs++;
    }
    if (n_obs < 30) {
        st.rejected = true;
        st.reject_reason = "too few valid obs";
        return st;
    }

    // Soft pose prior anchored to the 4-DoF Pose Graph initialization: preserves metric scale
    // and gravity roll/pitch without fighting visual reprojection residuals.
    if (prior_r_deg > 0.0 && prior_p_m > 0.0) {
        const double sr = prior_r_deg * M_PI / 180.0;
        for (size_t i = 0; i < nk; i++) {
            if (snap->kfs[i].fixed) continue;
            prob.AddResidualBlock(new ba::PosePriorCost(snap->kfs[i].T_cw, sr, prior_p_m), nullptr, poses[i].x);
        }
    }

    ceres::Solver::Options opt;
    opt.linear_solver_type = ceres::SPARSE_SCHUR;
    opt.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
    opt.max_num_iterations = std::max(1, max_iters);
    opt.num_threads = 1;
    opt.minimizer_progress_to_stdout = false;

    ceres::Solver::Summary sum;
    ceres::Solve(opt, &prob, &sum);

    st.n_free = n_free;
    st.n_fixed = n_fixed;
    st.n_points = (int)np;
    st.n_obs = n_obs;
    st.cost0 = sum.initial_cost;
    st.cost1 = sum.final_cost;

    if (!std::isfinite(st.cost0) || !std::isfinite(st.cost1) || !sum.IsSolutionUsable() || st.cost1 > st.cost0 * 1.05) {
        char b[160];
        std::snprintf(b, sizeof b, "cost unusable (%.3g -> %.3g)", st.cost0, st.cost1);
        st.rejected = true;
        st.reject_reason = b;
        return st;
    }

    // Validate poses & chain scale ratio before accepting
    double l0 = 0.0, l1 = 0.0;
    std::vector<SE3> new_poses(nk);
    for (size_t i = 0; i < nk; i++) {
        new_poses[i] = poses[i].get();
        if (!new_poses[i].t.allFinite() || !new_poses[i].R.allFinite()) {
            st.rejected = true;
            st.reject_reason = "non-finite pose";
            return st;
        }
        if (i > 0) {
            l0 += (snap->kfs[i].T_cw.center() - snap->kfs[i - 1].T_cw.center()).norm();
            l1 += (new_poses[i].center() - new_poses[i - 1].center()).norm();
        }
    }
    st.scale_ratio = l0 > 1e-6 ? l1 / l0 : 1.0;
    if (st.scale_ratio < 0.85 || st.scale_ratio > 1.15) {
        char b[120];
        std::snprintf(b, sizeof b, "scale ratio %.3f out of [0.85, 1.15]", st.scale_ratio);
        st.rejected = true;
        st.reject_reason = b;
        return st;
    }

    for (size_t i = 0; i < nk; i++) snap->kfs[i].T_cw = new_poses[i];
    for (size_t i = 0; i < np; i++) {
        if (Xs[i].allFinite()) snap->pts[i].X = Xs[i];
    }
    return st;
}

}  // namespace ls
