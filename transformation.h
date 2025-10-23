#ifndef TRANSFORMATION_H
#define TRANSFORMATION_H

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <stdexcept>

class Transformation
{
public:
    // Constructors
    Transformation();
    Transformation(const Eigen::Matrix4d& matrix);
    Transformation(const Eigen::Vector3d& translation, const Eigen::Matrix3d& rotation);

    /**
     * @brief Create transformation from translation and KUKA iiwa ABC Euler angles
     * @param x Translation in X direction (mm or m depending on your units)
     * @param y Translation in Y direction
     * @param z Translation in Z direction
     * @param a Rotation around Z axis (degrees)
     * @param b Rotation around Y axis (degrees)
     * @param c Rotation around X axis (degrees)
     * @note KUKA ABC convention: Z-Y-X extrinsic rotations (equivalent to X-Y-Z intrinsic)
     */
    static Transformation fromKukaABC(double x, double y, double z,
                                       double a, double b, double c);

    /**
     * @brief Create transformation from translation and Euler angles in radians
     * @param translation Translation vector
     * @param a Rotation around Z axis (radians)
     * @param b Rotation around Y axis (radians)
     * @param c Rotation around X axis (radians)
     */
    static Transformation fromEulerRadians(const Eigen::Vector3d& translation,
                                           double a, double b, double c);

    // Getters
    Eigen::Matrix4d getMatrix() const { return m_matrix; }
    Eigen::Vector3d getTranslation() const;
    Eigen::Matrix3d getRotation() const;

    /**
     * @brief Get Euler angles in KUKA ABC convention (degrees)
     * @return Vector3d with [A, B, C] angles in degrees
     */
    Eigen::Vector3d getKukaABC() const;

    /**
     * @brief Get Euler angles in radians (Z-Y-X convention)
     * @return Vector3d with [a, b, c] angles in radians
     */
    Eigen::Vector3d getEulerRadians() const;

    // Operations
    Transformation inverse() const;
    Transformation operator*(const Transformation& other) const;
    Eigen::Vector3d operator*(const Eigen::Vector3d& point) const;

    // Setters
    void setTranslation(const Eigen::Vector3d& translation);
    void setRotation(const Eigen::Matrix3d& rotation);
    void setMatrix(const Eigen::Matrix4d& matrix);

    // Utility
    void print() const;

    /**
     * @brief Compute the adjoint matrix for velocity transformation
     * Transforms velocities/twists from one frame to another
     * @return 6x6 Adjoint matrix
     */
    Eigen::Matrix<double, 6, 6> getAdjoint() const;

    /**
     * @brief Transform a spatial velocity (twist) to another frame
     * @param velocity 6D velocity vector [linear_vel, angular_vel]
     * @return Transformed velocity in the new frame
     */
    Eigen::Matrix<double, 6, 1> transformVelocity(const Eigen::Matrix<double, 6, 1>& velocity) const;

    /**
     * @brief Transform spatial force/wrench to another frame
     * @param wrench 6D wrench vector [force, moment]
     * @return Transformed wrench in the new frame
     */
    Eigen::Matrix<double, 6, 1> transformWrench(const Eigen::Matrix<double, 6, 1>& wrench) const;

private:
    Eigen::Matrix4d m_matrix;

    static double degToRad(double degrees) { return degrees * M_PI / 180.0; }
    static double radToDeg(double radians) { return radians * 180.0 / M_PI; }

    void validateMatrix() const;
};

#endif // TRANSFORMATION_H
