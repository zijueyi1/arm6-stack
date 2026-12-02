// SPDX-License-Identifier: MIT
// MIT attribution and third-party notices: see NOTICE.

#include "arm6_ctrl/tcp_kinematics.hpp"

#include <cmath>

namespace arm6_ctrl
{

// --- TCP position --------------------------------------------------------
Eigen::Vector3d getTcpPos(moveit::core::RobotState& st)
{
    st.update(true);
    const auto* tcp_link = st.getRobotModel()->getLinkModel(kTcpLink);
    if (tcp_link != nullptr)
        return st.getGlobalLinkTransform(tcp_link).translation();

    const auto& T = st.getGlobalLinkTransform(kEeLink);
    return T.translation() + T.rotation() * Eigen::Vector3d(0, kTcpOffsetFromLink6, 0);
}

// --- 3D position IK solver (DLS) -----------------------------------------
// Compensating joints: J3, J4, J5 -> 3 DOF for 3D position constraint (exact)
bool solvePositionIK(
    moveit::core::RobotState& st,
    const Eigen::Vector3d& target_pos,
    const std::vector<std::string>& comp_joints,
    const moveit::core::JointModelGroup* jmg,
    double tol,               // 2mm
    int max_iter,
    rclcpp::Logger* dbg,
    int dbg_id)               // waypoint ID for debug
{
    const int N = comp_joints.size();
    const double delta = 0.0005;
    bool do_log = (dbg != nullptr && dbg_id >= 0);

    for (int iter = 0; iter < max_iter; ++iter) {
        Eigen::Vector3d cur = getTcpPos(st);
        Eigen::Vector3d err = target_pos - cur;
        double e = err.norm();

        if (do_log && (iter == 0 || iter == 5 || iter == 50 || iter == max_iter-1)) {
            RCLCPP_WARN(*dbg,
                "  IK[wp%d] iter=%d err=%.2fmm (%.4f,%.4f,%.4f)",
                dbg_id, iter, e*1000, err.x(), err.y(), err.z());
        }

        if (e < tol) return true;

        // Build 3xN position Jacobian
        Eigen::MatrixXd J(3, N);
        for (int j = 0; j < N; ++j) {
            double q0 = st.getVariablePosition(comp_joints[j]);
            st.setVariablePosition(comp_joints[j], q0 + delta);
            Eigen::Vector3d pert = getTcpPos(st);
            J.col(j) = (pert - cur) / delta;
            st.setVariablePosition(comp_joints[j], q0);
        }

        // DLS: dq = J^T (J J^T + λ²I)^{-1} err
        double lambda = 0.005 + 0.02 * e;
        Eigen::Matrix3d JJt = J * J.transpose()
                            + lambda * lambda * Eigen::Matrix3d::Identity();
        Eigen::VectorXd dq = J.transpose() * JJt.ldlt().solve(err);

        // Clamp step size
        if (dq.norm() > 0.15)
            dq *= 0.15 / dq.norm();

        for (int j = 0; j < N; ++j)
            st.setVariablePosition(comp_joints[j],
                st.getVariablePosition(comp_joints[j]) + dq(j));

        // Clamp to joint limits
        st.enforceBounds(jmg);
    }

    // Final check
    double final_e = (target_pos - getTcpPos(st)).norm();
    if (do_log) {
        RCLCPP_ERROR(*dbg, "  IK[wp%d] final failure: err=%.2fmm", dbg_id, final_e*1000);
    }
    return final_e < tol * 2.0;
}

// --- Sinusoidal swing sequence -------------------------------------------
// Generate continuous multi-cycle sine sequence with closed endpoints
std::vector<double> makeSinSwing(
    double center, double amp, int pts_per_cycle, int cycles, double phase)
{
    if (pts_per_cycle <= 0 || cycles <= 0) {
        return {};
    }
    const int total = pts_per_cycle * cycles;
    std::vector<double> s;
    s.reserve(static_cast<size_t>(total) + 1);
    for (int i = 0; i <= total; ++i) {
        double t = 2.0 * M_PI * i / pts_per_cycle;
        s.push_back(center + amp * std::sin(t + phase));
    }
    return s;
}

}  // namespace arm6_ctrl
