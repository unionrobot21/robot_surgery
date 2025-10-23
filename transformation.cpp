#include "transformation.h"
#include<iostream>
/**
 * @brief Class representing a 3D homogeneous transformation matrix
 * Supports translation, rotation, multiplication, and inverse operations
 */
Transformation::Transformation()
{
    this->m_matrix = Eigen::Matrix4d::Identity();
}
Transformation::Transformation(const Eigen::Matrix4d& matrix)
{
    m_matrix=matrix;
    validateMatrix();
}

Transformation::Transformation(const Eigen::Vector3d &translation, const Eigen::Matrix3d &rotation)
{
    m_matrix=Eigen::Matrix4d::Identity();
    m_matrix.block<3,3>(0,0)=rotation;
    m_matrix.block<3,1>(0,3)=translation;

}

Transformation Transformation::fromKukaABC(double x, double y, double z, double a, double b, double c)
{
    double aRad=degToRad(a);
    double bRad=degToRad(b);
    double cRad=degToRad(c);

    Eigen::Vector3d translation(x,y,z);
    return fromEulerRadians(translation,aRad,bRad,cRad);
}

Transformation Transformation::fromEulerRadians(const Eigen::Vector3d &translation, double a, double b, double c)
{
    Eigen::Matrix3d rotZ, rotY, rotX;
    rotZ<<cos(a),-sin(a),0,
            sin(a),cos(a),0,
            0,0,1;
    rotY <<cos(b),0,sin(b),
            0,1,0,
            -sin(b),0,cos(b);
    rotX <<1, 0, 0,
            0, cos(c),-sin(c),
            0, sin(c),cos(c);

    Eigen::Matrix3d rotation = rotZ*rotY*rotX;
    return Transformation(translation,rotation);
}

Eigen::Vector3d Transformation::getTranslation() const
{
    return this->m_matrix.block<3,1>(0,3);
}

Eigen::Matrix3d Transformation::getRotation() const
{
    return this->m_matrix.block<3,3>(0,0);
}

Eigen::Vector3d Transformation::getKukaABC() const
{
    Eigen::Vector3d eulerRad = this->getEulerRadians();
    return Eigen::Vector3d(radToDeg(eulerRad(0)),radToDeg(eulerRad(1)),radToDeg(eulerRad(2)));
}

Eigen::Vector3d Transformation::getEulerRadians() const
{
    // inverse kinematics for Euler ZYX
    Eigen::Matrix3d R=getRotation();

    double sy = sqrt(R(0,0) * R(0,0) + R(1,0) * R(1,0)); // gimbal lock check
       bool singular = sy < 1e-6;

       double a, b, c; // Z-Y-X angles

       if (!singular) {
           c = atan2(R(2,1), R(2,2));  // X rotation
           b = atan2(-R(2,0), sy);      // Y rotation
           a = atan2(R(1,0), R(0,0));   // Z rotation
       } else {
           c = atan2(-R(1,2), R(1,1));
           b = atan2(-R(2,0), sy);
           a = 0;
       }

       return Eigen::Vector3d(a, b, c);
}

Transformation Transformation::inverse() const
{
    Eigen::Matrix3d R=getRotation();
    Eigen::Vector3d t=getTranslation();

    Eigen::Matrix3d R_inv = R.transpose(); // RR^t=I
    Eigen::Vector3d t_inv = -R_inv*t;
    return Transformation(t_inv,R_inv);
}

Transformation Transformation::operator*(const Transformation &other) const
{
    return Transformation(this->m_matrix*other.m_matrix);
}

void Transformation::setTranslation(const Eigen::Vector3d &translation)
{
 this->m_matrix.block<3,1>(0,3) = translation;
}

void Transformation::setRotation(const Eigen::Matrix3d &rotation)
{
 this->m_matrix.block<3,3>(0,0) = rotation;
}

void Transformation::setMatrix(const Eigen::Matrix4d &matrix)
{
    this->m_matrix=matrix;
    validateMatrix();
}

void Transformation::print() const
{
        std::cout << "Transformation Matrix:\n" << m_matrix << "\n\n";

        Eigen::Vector3d trans = getTranslation();
        std::cout << "Translation: [" << trans(0) << ", "
                  << trans(1) << ", " << trans(2) << "]\n";

        Eigen::Vector3d abc = getKukaABC();
        std::cout << "KUKA ABC (degrees): [A=" << abc(0) << ", B="
                  << abc(1) << ", C=" << abc(2) << "]\n";
}

Eigen::Matrix<double, 6, 6> Transformation::getAdjoint() const
{
        Eigen::Matrix3d R = getRotation();
      Eigen::Vector3d p = getTranslation();
      // Create skew-symmetric matrix from translation vector
          Eigen::Matrix3d p_skew;
          p_skew <<     0, -p(2),  p(1),
                    p(2),     0, -p(0),
                   -p(1),  p(0),     0;

          // Build 6x6 adjoint matrix
          // [R    0]
          // [p̂R  R]
          Eigen::Matrix<double, 6, 6> adjoint;
          adjoint.block<3,3>(0,0) = R;
          adjoint.block<3,3>(0,3) = Eigen::Matrix3d::Zero();
          adjoint.block<3,3>(3,0) = p_skew * R;
          adjoint.block<3,3>(3,3) = R;

          return adjoint;
}

Eigen::Matrix<double, 6, 1> Transformation::transformVelocity(const Eigen::Matrix<double, 6, 1> &velocity) const
{
   return getAdjoint() * velocity;
}
Eigen::Matrix<double, 6, 1> Transformation::transformWrench(
    const Eigen::Matrix<double, 6, 1>& wrench) const
{
    // Wrench transforms with transpose of adjoint
    return getAdjoint().transpose() * wrench;
}
Eigen::Vector3d Transformation::operator*(const Eigen::Vector3d& point) const
{
    Eigen::Vector4d p(point(0),point(1),point(2),1);

    return (this->m_matrix*p).block<3,1>(0,3);
}

void Transformation::validateMatrix() const
{
    // Check if bottom row is [0, 0, 0, 1]
        if (std::abs(m_matrix(3,3) - 1.0) > 1e-6 ||
            std::abs(m_matrix(3,0)) > 1e-6 ||
            std::abs(m_matrix(3,1)) > 1e-6 ||
            std::abs(m_matrix(3,2)) > 1e-6) {
            throw std::invalid_argument("Invalid homogeneous transformation matrix");
        }

        // Check if rotation part is orthogonal
        Eigen::Matrix3d R = getRotation();
        Eigen::Matrix3d shouldBeIdentity = R * R.transpose();
        if ((shouldBeIdentity - Eigen::Matrix3d::Identity()).norm() > 1e-3) {
            throw std::invalid_argument("Rotation matrix is not orthogonal");
        }
}
