#include "trajectorytracker.h"
#include <iostream>

TrajectoryTracker::TrajectoryTracker(const Transformation& T_flange_to_eef_base)
    : m_T_flange_to_eef_base(T_flange_to_eef_base)
{
}

void TrajectoryTracker::addPoint(double timestamp, const Transformation &T_kuka_base_to_flange, const Eigen::Vector3d &eef_position)
{
    // Transform EEF position to KUKA base frame
        Eigen::Vector3d position_kuka_base =
            transformToKukaBase(T_kuka_base_to_flange, eef_position);

        // Create and store trajectory point
        m_trajectory.emplace_back(timestamp,
                                 position_kuka_base,
                                 eef_position,
                                  T_kuka_base_to_flange);
}

Eigen::Vector3d TrajectoryTracker::transformToKukaBase(const Transformation &T_kuka_base_to_flange, const Eigen::Vector3d &eef_position) const
{
     //Transformation chain:
        // KUKA_base ← flange ← EEF_base ← point

        // Step 1: Transform point from EEF base frame to flange frame
        // Point is in EEF base frame, transform by T_flange_to_eef_base
        Eigen::Vector3d position_in_flange = m_T_flange_to_eef_base * eef_position;

        // Step 2: Transform from flange frame to KUKA base frame
        Eigen::Vector3d position_in_kuka_base =
            T_kuka_base_to_flange * position_in_flange;

        return position_in_kuka_base;
}

TrajectoryPoint TrajectoryTracker::getPoint(size_t index) const
{
    if (index >= m_trajectory.size()) {
           throw std::out_of_range("Trajectory point index out of range");
       }
       return m_trajectory[index];
}
Eigen::Vector3d TrajectoryTracker::getPositionInKukaBase(size_t index) const
{
    return getPoint(index).position_kuka_base;
}

void TrajectoryTracker::printTrajectory() const
{
    std::cout << "\n╔════════════════════════════════════════════════════════════╗\n";
    std::cout << "║                    TRAJECTORY SUMMARY                      ║\n";
    std::cout << "╚════════════════════════════════════════════════════════════╝\n\n";

    std::cout << "Total points: " << m_trajectory.size() << "\n";

    if (m_trajectory.empty()) {
        std::cout << "No trajectory points recorded.\n";
        return;
    }

    std::cout << "Time range: " << m_trajectory.front().timestamp
              << " → " << m_trajectory.back().timestamp << " seconds\n";
    std::cout << "Duration: " << (m_trajectory.back().timestamp - m_trajectory.front().timestamp)
              << " seconds\n\n";

    std::cout << std::fixed << std::setprecision(3);
    std::cout << "─────────────────────────────────────────────────────────────\n";
    std::cout << " Time    | EEF Position (mm)        | KUKA Base Position (mm)\n";
    std::cout << "─────────────────────────────────────────────────────────────\n";

    for (const auto& point : m_trajectory) {
        std::cout << std::setw(7) << point.timestamp << " | ";
        std::cout << "(" << std::setw(7) << point.position_eef(0) << ", "
                  << std::setw(7) << point.position_eef(1) << ", "
                  << std::setw(7) << point.position_eef(2) << ") | ";
        std::cout << "(" << std::setw(7) << point.position_kuka_base(0) << ", "
                  << std::setw(7) << point.position_kuka_base(1) << ", "
                  << std::setw(7) << point.position_kuka_base(2) << ")\n";
    }
    std::cout << "─────────────────────────────────────────────────────────────\n\n";
}

void TrajectoryTracker::printPoint(size_t index) const
{
    const TrajectoryPoint& pt = getPoint(index);

    std::cout << "\n=== Trajectory Point " << index << " ===\n";
    std::cout << "Timestamp: " << pt.timestamp << " s\n\n";

    std::cout << "EEF Position (in EEF frame):\n";
    std::cout << "  [" << pt.position_eef(0) << ", "
              << pt.position_eef(1) << ", "
              << pt.position_eef(2) << "] mm\n\n";

    std::cout << "KUKA Base Position (in base frame):\n";
    std::cout << "  [" << pt.position_kuka_base(0) << ", "
              << pt.position_kuka_base(1) << ", "
              << pt.position_kuka_base(2) << "] mm\n\n";

    std::cout << "KUKA Flange Pose:\n";
    Eigen::Vector3d flange_pos = pt.T_kuka_flange.getTranslation();
    Eigen::Vector3d flange_abc = pt.T_kuka_flange.getKukaABC();
    std::cout << "  Position: [" << flange_pos(0) << ", "
              << flange_pos(1) << ", " << flange_pos(2) << "] mm\n";
    std::cout << "  ABC: [" << flange_abc(0) << ", "
              << flange_abc(1) << ", " << flange_abc(2) << "] deg\n";
}

void TrajectoryTracker::exportToCSV(const std::string& filename) const
{
    std::ofstream file(filename);
    if (!file.is_open()) {
        throw std::runtime_error("Cannot open file: " + filename);
    }

    // Write header
    file << "timestamp,";
    file << "eef_x,eef_y,eef_z,";
    file << "kuka_base_x,kuka_base_y,kuka_base_z,";
    file << "flange_x,flange_y,flange_z,";
    file << "flange_a,flange_b,flange_c\n";

    // Write data
    file << std::fixed << std::setprecision(6);
    for (const auto& point : m_trajectory) {
        Eigen::Vector3d flange_pos = point.T_kuka_flange.getTranslation();
        Eigen::Vector3d flange_abc = point.T_kuka_flange.getKukaABC();

        file << point.timestamp << ",";
        file << point.position_eef(0) << ","
             << point.position_eef(1) << ","
             << point.position_eef(2) << ",";
        file << point.position_kuka_base(0) << ","
             << point.position_kuka_base(1) << ","
             << point.position_kuka_base(2) << ",";
        file << flange_pos(0) << ","
             << flange_pos(1) << ","
             << flange_pos(2) << ",";
        file << flange_abc(0) << ","
             << flange_abc(1) << ","
             << flange_abc(2) << "\n";
    }

    file.close();
    std::cout << "Trajectory exported to: " << filename << "\n";
}
double TrajectoryTracker::getTotalDistance() const
{
    if (m_trajectory.size() < 2) {
        return 0.0;
    }

    double total_distance = 0.0;
    for (size_t i = 1; i < m_trajectory.size(); ++i) {
        Eigen::Vector3d diff = m_trajectory[i].position_kuka_base -
                               m_trajectory[i-1].position_kuka_base;
        total_distance += diff.norm();
    }

    return total_distance;
}

Eigen::Vector3d TrajectoryTracker::getAverageVelocity() const
{
    if (m_trajectory.size() < 2) {
        return Eigen::Vector3d::Zero();
    }

    Eigen::Vector3d displacement =
        m_trajectory.back().position_kuka_base -
        m_trajectory.front().position_kuka_base;

    double duration = m_trajectory.back().timestamp -
                     m_trajectory.front().timestamp;

    if (duration < 1e-6) {
        return Eigen::Vector3d::Zero();
    }

    return displacement / duration;
}
