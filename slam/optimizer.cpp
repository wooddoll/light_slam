#include "optimizer.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <map>
#include <memory>

#include <ceres/ceres.h>

#include "ba_costs.h"

namespace ls {
namespace {
using namespace ba;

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
};

// the BA core shared by local and global BA
BaStats run_ba(Map &map, const std::vector<KeyFrame *> &free_kfs, const std::vector<KeyFrame *> &fixed_kfs,
               const std::vector<MapPoint *> &pts, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p, int iters1,
               int iters2, const ImuBa *imu = nullptr)
{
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
        if (!mp->X.allFinite()) continue;  // never feed a broken point to the solver
        const auto so = mp->sorted_obs();
        if (inv) {
            int best_oct = 99;
            for (auto &o : so) {
                if (!is_free.count(o.first) || !is_free[o.first]) continue;
                const int oc = o.first->f->kps[o.second].octave;
                if (oc < best_oct) best_oct = oc, host[i] = o.first;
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
            if (inv && o.first == host[i]) continue;
            // a view with the start point behind it would make the initial cost not evaluable:
            // that observation is dropped as an outlier up front
            if ((o.first->T_cw * X0).z() < 1e-6) {
                pre_out.push_back({mp, o.first});
                continue;
            }
            const int oc = o.first->f->kps[o.second].octave;
            const Vec2 &u = o.first->f->kpu[o.second];
            PoseBlock *pb = it->second.get();
            ceres::ResidualBlockId id;
            if (inv) {
                PoseBlock *hb = poses[host[i]].get();
                id = prob.AddResidualBlock(new ReprojInvDepth(Proj(u, 1.0 / pyr.s[oc], cam), bearing[i]), loss, hb->x, pb->x, &rho[i]);
            } else {
                id = prob.AddResidualBlock(new ReprojXYZ(Proj(u, 1.0 / pyr.s[oc], cam)), loss, pb->x, X[i].data());
            }
            obs.push_back({id, mp, o.first, o.second});
            n_res++;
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
            auto pi = pred.find(kj);
            if (!kj->has_imu || kj->imu_break || pi == pred.end()) continue;
            KeyFrame *ki = pi->second;
            if (!ki->has_imu || kj->t - ki->t > imu->max_dt) continue;
            ImuPreint pre;
            if (!preintegrate(*imu->imu, ki->t, kj->t, ki->ba, ki->bg, imu->noise, &pre)) continue;
            if (!poses.count(ki)) {  // predecessor outside the window: fixed
                poses[ki].reset(new PoseBlock), poses[ki]->set(ki->T_cw), is_free[ki] = false;
                prob.AddParameterBlock(poses[ki]->x, 7, &pman);
            }
            const bool fi = !is_free[ki];
            double *vi = vb_of(ki, fi), *vj = vb_of(kj, false);
            prob.AddResidualBlock(new ImuCost(pre, imu->T_bc, imu->G), nullptr, poses[ki]->x, vi, poses[kj]->x, vj);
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
        const double th = p.outlier_px * pyr.s[oc];
        return (cam.project(Xc) - o.k->f->kpu[o.idx]).squaredNorm() > th * th;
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
        if (is_free[kv.first]) {
            const auto &d = kv.second;
            if (!std::all_of(d.begin(), d.end(), [](double v) { return std::isfinite(v); })) continue;
            kv.first->v = Vec3(d[0], d[1], d[2]), kv.first->ba = Vec3(d[3], d[4], d[5]), kv.first->bg = Vec3(d[6], d[7], d[8]);
        }
    for (size_t i = 0; i < pts.size(); i++) {
        if (!used[i]) continue;
        const Vec3 Xn = point_of(i);
        if (Xn.allFinite()) pts[i]->X = Xn;
    }
    for (size_t j = 0; j < obs.size(); j++) {
        if (!out[j]) {
            const Vec3 Xc = obs[j].k->T_cw * obs[j].p->X;
            const int oc = obs[j].k->f->kps[obs[j].idx].octave;
            const double th = p.outlier_px * pyr.s[oc];
            out[j] = Xc.z() <= 0 || (cam.project(Xc) - obs[j].k->f->kpu[obs[j].idx]).squaredNorm() > th * th;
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

}  // namespace

int optimize_pose(Frame &f, const PinholeCamera &cam, const Pyramid &pyr, double huber2, const PosePrior *prior)
{
    PoseBlock pb;
    pb.set(f.T_cw);
    ceres::Problem::Options po;
    po.manifold_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    po.loss_function_ownership = ceres::DO_NOT_TAKE_OWNERSHIP;
    PoseManifold pman;
    ceres::HuberLoss loss(std::sqrt(huber2));
    int inliers = 0;
    std::vector<int> idx;
    for (int i = 0; i < (int)f.mps.size(); i++)
        if (f.mps[i] && !f.mps[i]->bad) idx.push_back(i);
    if (idx.size() < 3) return 0;
    std::vector<char> outl(f.mps.size(), 0);
    for (int pass = 0; pass < 2; pass++) {
        ceres::Problem prob(po);
        prob.AddParameterBlock(pb.x, 7, &pman);
        int n = 0;
        for (int i : idx) {
            if (outl[i]) continue;
            const int oc = f.f->kps[i].octave;
            prob.AddResidualBlock(new ReprojFixedPoint(Proj(f.f->kpu[i], 1.0 / pyr.s[oc], cam), f.mps[i]->X), &loss, pb.x);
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
            const Vec3 Xc = T * f.mps[i]->X;
            const int oc = f.f->kps[i].octave;
            const double chi2 = Xc.z() <= 0 ? 1e9 : (cam.project(Xc) - f.f->kpu[i]).squaredNorm() * pyr.inv_s2[oc];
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
        const Vec3 Xc = R * Xw + t;
        if (Xc.z() < 1e-6) continue;
        const int oc = f.f->kps[i].octave;
        const Proj proj(f.f->kpu[i], 1.0 / pyr.s[oc], cam);
        double r[2];
        Eigen::Matrix<double, 2, 3> Jp;
        proj.eval(Xc, r, &Jp);
        Eigen::Matrix<double, 2, 6> J;
        J.leftCols<3>() = Jp;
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

BaStats local_ba(Map &map, KeyFrame *kf, const PinholeCamera &cam, const Pyramid &pyr, const BaParams &p, const ImuBa *imu)
{
    std::vector<KeyFrame *> free_kfs = {kf};
    for (auto *k : kf->best_covis(p.max_free))
        if (!k->bad) free_kfs.push_back(k);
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
            for (const auto &o : mp->obs)
                if (o.first->local_ba_for == kf->id) fobs++;
            ranked.push_back({fobs * 1000 + (int)mp->obs.size(), mp});
        }
        std::partial_sort(ranked.begin(), ranked.begin() + p.max_pts, ranked.end(), [](const auto &a, const auto &b) {
            return a.first != b.first ? a.first > b.first : a.second->id > b.second->id;
        });
        pts.resize(p.max_pts);
        for (int i = 0; i < p.max_pts; i++) pts[i] = ranked[i].second;
        std::sort(pts.begin(), pts.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });
    }
    // fixed ring: other keyframes observing local points, by shared count
    IdMap<KeyFrame, int> shared;
    for (auto *mp : pts)
        for (auto &o : mp->obs)
            if (o.first->local_ba_for != kf->id && !o.first->bad) shared[o.first]++;
    std::vector<std::pair<int, KeyFrame *>> ring;
    for (auto &s : shared) ring.push_back({-s.second, s.first});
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
    return run_ba(map, free_kfs, fixed_kfs, pts, cam, pyr, p, p.iters1, p.iters2, imu);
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

}  // namespace ls
