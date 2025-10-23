#ifndef TRAJECTORYTRACKER_H
#define TRAJECTORYTRACKER_H
#include "transformation.h"
#include <vector>
#include <string>
#include <fstream>
#include <iomanip>
struct TrajectoryPoint
{
    double timestamp;                    // Time when point was recorded
    Eigen::Vector3d position_kuka_base; // Position in KUKA base frame
    Eigen::Vector3d position_eef;       // Original position in EEF frame
    Transformation T_kuka_flange;       // KUKA flange pose at this time

    TrajectoryPoint(double t,
                   const Eigen::Vector3d& pos_base,
                   const Eigen::Vector3d& pos_eef,
                   const Transformation& T_flange)
        : timestamp(t)
        , position_kuka_base(pos_base)
        , position_eef(pos_eef)
        , T_kuka_flange(T_flange)
    {}
};
class TrajectoryTracker
{
public:
            TrajectoryTracker(const Transformation& T_flange_to_eef_base); // Flange_to_viky_base from design
            void addPoint(double timestamp,const Transformation& T_kuka_base_to_flange,const Eigen::Vector3d& eef_position);
            Eigen::Vector3d transformToKukaBase(const Transformation& T_kuka_base_to_flange, const Eigen::Vector3d& eef_position) const;
     // Getters
            const std::vector &getTrajectory() const { return m_trajectory; }
            size_t getPointCount() const { return m_trajectory.size(); }
            const Transformation& getFlangeToEefTransform() const { return m_T_flange_to_eef_base; }
     // Trajectory operations
             void clear() { m_trajectory.clear(); }
             TrajectoryPoint getPoint(size_t index) const;
             Eigen::Vector3d getPositionInKukaBase(size_t index) const;

    // Display and export
             void printTrajectory() const;
             void printPoint(size_t index) const;
             void exportToCSV(const std::string& filename) const;

     // Analysis
             double getTotalDistance() const;
             Eigen::Vector3d getAverageVelocity() const;

private:
             Transformation m_T_flange_to_eef_base;  // Fixed transform: flange → EEF base
             std::vector<TrajectoryPoint> m_trajectory;
};

#endif // TRAJECTORYTRACKER_H
