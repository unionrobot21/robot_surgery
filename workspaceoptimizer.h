#ifndef WORKSPACEOPTIMIZER_H
#define WORKSPACEOPTIMIZER_H
#include "trajectorytracker.h"
#include <iostream>

struct ConicalWorkspace
{
    double max_translation;  // Maximum reach distance (mm)
    double max_angle_xy;     // Maximum angle from Z-axis in XY plane (degrees)
    double max_angle_z;      // Maximum angle from Z-axis in Z direction (degrees)

    ConicalWorkspace(double translation, double angle_xy, double angle_z)
        : max_translation(translation)
        , max_angle_xy(angle_xy)
        , max_angle_z(angle_z)
    {}

    /**
     * @brief Check if a point is within the workspace
     * @param point Position in EEF base frame
     * @return true if point is reachable
     */
    bool isPointInWorkspace(const Eigen::Vector3d& point) const
    {
        // Check translation limit
        double distance = point.norm();
        if (distance > max_translation) {
            return false;
        }

        // Check angular limits (cone constraints)
        if (distance < 1e-6) {
            return true;  // Point at origin is always valid
        }

        // Calculate angles from Z-axis
        double angle_from_z = acos(point(2) / distance) * 180.0 / M_PI;

        // Project to XY plane
        double xy_distance = sqrt(point(0)*point(0) + point(1)*point(1));
        double angle_xy = atan2(xy_distance, point(2)) * 180.0 / M_PI;

        // Check if within cone
        if (angle_from_z > max_angle_z) {
            return false;
        }

        if (angle_xy > max_angle_xy) {
            return false;
        }

        return true;
    }

    void print() const
    {
        std::cout << "Conical Workspace Parameters:\n";
        std::cout << "  Max translation: " << max_translation << " mm\n";
        std::cout << "  Max XY angle: " << max_angle_xy << " degrees\n";
        std::cout << "  Max Z angle: " << max_angle_z << " degrees\n";
    }
};
struct TransformedTrajectory
{
    std::vector<Eigen::Vector3d> points_in_eef;  // Trajectory in EEF frame
    std::vector<double> timestamps;               // Original timestamps
    Transformation optimal_flange_pose;           // The fixed flange position used
    bool all_points_reachable;                    // Whether all points fit in workspace
    std::vector<bool> reachability_mask;          // Per-point reachability

    size_t getReachableCount() const
    {
        return std::count(reachability_mask.begin(), reachability_mask.end(), true);
    }

    void print() const
    {
        std::cout << "\n=== Transformed Trajectory ===\n";
        std::cout << "Total points: " << points_in_eef.size() << "\n";
        std::cout << "Reachable points: " << getReachableCount()
                  << " / " << points_in_eef.size() << "\n";
        std::cout << "All reachable: " << (all_points_reachable ? "YES ✓" : "NO ✗") << "\n\n";

        std::cout << "Optimal Flange Pose:\n";
        optimal_flange_pose.print();
    }
};
class WorkspaceOptimizer
{
public:
    WorkspaceOptimizer(const ConicalWorkspace& workspace,
                       const Transformation& T_flange_to_eef);

    /**
     * @brief Find optimal flange position that minimizes movement from last position
     * @param trajectory The recorded trajectory in KUKA base frame
     * @param last_flange_pose Previous flange position to minimize movement from
     * @return Optimal flange pose
     */
    Transformation findOptimalFlangePose(
        const std::vector<TrajectoryPoint>& trajectory,
        const Transformation& last_flange_pose);

    /**
     * @brief Transform trajectory from KUKA base back to EEF frame
     * @param trajectory Original trajectory in KUKA base
     * @param fixed_flange_pose The fixed flange position to use
     * @return Transformed trajectory with reachability info
     */
    TransformedTrajectory transformTrajectoryToEEF(
        const std::vector<TrajectoryPoint>& trajectory,
        const Transformation& fixed_flange_pose);

    /**
     * @brief Check if all trajectory points are reachable from a given flange pose
     * @param trajectory_points Points in KUKA base frame
     * @param flange_pose Candidate flange position
     * @return Pair of (all_reachable, reachability_mask)
     */
    std::pair<bool, std::vector<bool>> checkTrajectoryReachability(
        const std::vector<Eigen::Vector3d>& trajectory_points,
        const Transformation& flange_pose);

    /**
     * @brief Compute centroid of trajectory points
     */
    Eigen::Vector3d computeTrajectoryCentroid(
        const std::vector<TrajectoryPoint>& trajectory) const;

    /**
     * @brief Score a flange pose (lower is better)
     * Considers: distance from last pose, workspace coverage
     */
    double scoreFlangePosition(
        const Transformation& candidate_pose,
        const Transformation& last_pose,
        const std::vector<Eigen::Vector3d>& trajectory_points);

    // Getters
    const ConicalWorkspace& getWorkspace() const { return m_workspace; }

private:
    ConicalWorkspace m_workspace;
    Transformation m_T_flange_to_eef;

    // Optimization parameters
    const double m_position_weight = 1.0;    // Weight for position distance
    const double m_orientation_weight = 0.5; // Weight for orientation distance
    const double m_coverage_penalty = 1000.0; // Penalty for unreachable points
};

class TrajectoryReplaySystem
{
public:
    TrajectoryReplaySystem(const ConicalWorkspace& workspace,
                          const Transformation& T_flange_to_eef)
        : m_optimizer(workspace, T_flange_to_eef)
        , m_T_flange_to_eef(T_flange_to_eef)
    {}

    /**
     * @brief Complete workflow: optimize and transform trajectory
     * @param tracker Trajectory tracker with recorded points
     * @param last_flange_pose Previous flange position
     * @return Transformed trajectory ready to send
     */
    TransformedTrajectory processTrajectory(
        const TrajectoryTracker& tracker,
        const Transformation& last_flange_pose)
    {
        std::cout << "\n╔════════════════════════════════════════════════════════════╗\n";
        std::cout << "║           TRAJECTORY PROCESSING WORKFLOW                  ║\n";
        std::cout << "╚════════════════════════════════════════════════════════════╝\n";

        // Step 1: Find optimal flange position
        std::cout << "\nStep 1: Finding optimal flange position...\n";
        const auto& trajectory = tracker.getTrajectory();
        Transformation optimal_flange =
            m_optimizer.findOptimalFlangePose(trajectory, last_flange_pose);

        // Step 2: Transform trajectory to EEF frame
        std::cout << "\nStep 2: Transforming trajectory to EEF frame...\n";
        TransformedTrajectory result =
            m_optimizer.transformTrajectoryToEEF(trajectory, optimal_flange);

        // Step 3: Summary
        std::cout << "\n" << std::string(60, '=') << "\n";
        result.print();
        std::cout << std::string(60, '=') << "\n";

        return result;
    }

    /**
     * @brief Send trajectory to EEF (implement based on your interface)
     * @param transformed_trajectory The trajectory in EEF frame
     * @param send_unreachable Whether to send unreachable points (with warning)
     */
    void sendTrajectoryToEEF(const TransformedTrajectory& transformed_trajectory,
                            bool send_unreachable = false)
    {
        std::cout << "\n=== Sending Trajectory to EEF ===\n";

        if (!transformed_trajectory.all_points_reachable && !send_unreachable) {
            std::cout << "ERROR: Not all points are reachable!\n";
            std::cout << "Set send_unreachable=true to send anyway (not recommended)\n";
            return;
        }

        size_t sent_count = 0;
        size_t skipped_count = 0;

        for (size_t i = 0; i < transformed_trajectory.points_in_eef.size(); ++i) {
            if (!transformed_trajectory.reachability_mask[i] && !send_unreachable) {
                skipped_count++;
                continue;
            }

            const auto& point = transformed_trajectory.points_in_eef[i];
            double timestamp = transformed_trajectory.timestamps[i];

            // TODO: Replace with your actual EEF communication
            // eef_interface.sendPoint(point, timestamp);

            sent_count++;

            // Display for demonstration
            if (i < 3 || i >= transformed_trajectory.points_in_eef.size() - 3) {
                std::cout << "  [" << timestamp << "s] → ["
                          << point(0) << ", " << point(1) << ", " << point(2) << "] mm";
                if (!transformed_trajectory.reachability_mask[i]) {
                    std::cout << " (UNREACHABLE!)";
                }
                std::cout << "\n";
            } else if (i == 3) {
                std::cout << "  ...\n";
            }
        }

        std::cout << "\nSent " << sent_count << " points to EEF\n";
        if (skipped_count > 0) {
            std::cout << "Skipped " << skipped_count << " unreachable points\n";
        }
    }

    /**
     * @brief Export transformed trajectory to CSV
     */
    void exportTransformedTrajectory(const TransformedTrajectory& traj,
                                     const std::string& filename)
    {
        std::ofstream file(filename);
        if (!file.is_open()) {
            throw std::runtime_error("Cannot open file: " + filename);
        }

        // Write header
        file << "timestamp,eef_x,eef_y,eef_z,reachable\n";

        // Write data
        file << std::fixed << std::setprecision(6);
        for (size_t i = 0; i < traj.points_in_eef.size(); ++i) {
            file << traj.timestamps[i] << ",";
            file << traj.points_in_eef[i](0) << ","
                 << traj.points_in_eef[i](1) << ","
                 << traj.points_in_eef[i](2) << ",";
            file << (traj.reachability_mask[i] ? "1" : "0") << "\n";
        }

        file.close();
        std::cout << "Transformed trajectory exported to: " << filename << "\n";
    }

private:
    WorkspaceOptimizer m_optimizer;
    Transformation m_T_flange_to_eef;
};
#endif // WORKSPACEOPTIMIZER_H
