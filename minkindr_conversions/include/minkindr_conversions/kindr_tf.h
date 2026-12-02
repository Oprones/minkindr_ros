#ifndef MINKINDR_CONVERSIONS_KINDR_TF_H
#define MINKINDR_CONVERSIONS_KINDR_TF_H

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <glog/logging.h>
#include <kindr/minimal/quat-transformation.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>

namespace tf2 {

// Convert between kindr/Eigen quaternions and tf2::Quaternion.
template <typename Scalar>
void quaternionKindrToTF(
    const kindr::minimal::RotationQuaternionTemplate<Scalar>& kindr,
    tf2::Quaternion* tf_type) {
  CHECK_NOTNULL(tf_type);
  const Eigen::Quaternion<Scalar>& q = kindr.toImplementation();
  tf_type->setValue(
      static_cast<tf2Scalar>(q.x()), static_cast<tf2Scalar>(q.y()),
      static_cast<tf2Scalar>(q.z()), static_cast<tf2Scalar>(q.w()));
}

template <typename Scalar>
void quaternionTFToKindr(
    const tf2::Quaternion& tf_type,
    kindr::minimal::RotationQuaternionTemplate<Scalar>* kindr) {
  CHECK_NOTNULL(kindr);
  Eigen::Quaternion<Scalar> quat(
      static_cast<Scalar>(tf_type.w()), static_cast<Scalar>(tf_type.x()),
      static_cast<Scalar>(tf_type.y()), static_cast<Scalar>(tf_type.z()));
  *kindr = kindr::minimal::RotationQuaternionTemplate<Scalar>(quat);
}

// Also the Eigen implementation version of this.
template <typename Scalar>
void quaternionKindrToTF(
    const Eigen::Quaternion<Scalar>& kindr, tf2::Quaternion* tf_type) {
  CHECK_NOTNULL(tf_type);
  tf_type->setValue(
      static_cast<tf2Scalar>(kindr.x()), static_cast<tf2Scalar>(kindr.y()),
      static_cast<tf2Scalar>(kindr.z()), static_cast<tf2Scalar>(kindr.w()));
}

template <typename Scalar>
void quaternionTFToKindr(
    const tf2::Quaternion& tf_type, Eigen::Quaternion<Scalar>* kindr) {
  CHECK_NOTNULL(kindr);
  *kindr = Eigen::Quaternion<Scalar>(
      static_cast<Scalar>(tf_type.w()), static_cast<Scalar>(tf_type.x()),
      static_cast<Scalar>(tf_type.y()), static_cast<Scalar>(tf_type.z()));
}

// Convert between Eigen 3D vectors and tf2::Vector3.
template <typename Scalar>
void vectorKindrToTF(
    const Eigen::Matrix<Scalar, 3, 1>& kindr, tf2::Vector3* tf_type) {
  CHECK_NOTNULL(tf_type);
  tf_type->setValue(
      static_cast<tf2Scalar>(kindr.x()), static_cast<tf2Scalar>(kindr.y()),
      static_cast<tf2Scalar>(kindr.z()));
}

template <typename Scalar>
void vectorTFToKindr(
    const tf2::Vector3& tf_type, Eigen::Matrix<Scalar, 3, 1>* kindr) {
  CHECK_NOTNULL(kindr);
  kindr->x() = static_cast<Scalar>(tf_type.x());
  kindr->y() = static_cast<Scalar>(tf_type.y());
  kindr->z() = static_cast<Scalar>(tf_type.z());
}

// Convert a kindr::minimal::QuatTransformation to a tf2::Transform.
template <typename Scalar>
void transformKindrToTF(
    const kindr::minimal::QuatTransformationTemplate<Scalar>& kindr,
    tf2::Transform* tf_type) {
  CHECK_NOTNULL(tf_type);
  tf2::Vector3 origin;
  tf2::Quaternion rotation;
  vectorKindrToTF(kindr.getPosition(), &origin);
  quaternionKindrToTF(kindr.getRotation(), &rotation);
  tf_type->setOrigin(origin);
  tf_type->setRotation(rotation);
}

template <typename Scalar>
void transformTFToKindr(
    const tf2::Transform& tf_type,
    kindr::minimal::QuatTransformationTemplate<Scalar>* kindr) {
  CHECK_NOTNULL(kindr);
  Eigen::Matrix<Scalar, 3, 1> position;
  Eigen::Quaternion<Scalar> rotation;

  quaternionTFToKindr(tf_type.getRotation(), &rotation);
  vectorTFToKindr(tf_type.getOrigin(), &position);

  // Enforce positive w.
  if (rotation.w() < 0) {
    rotation.coeffs() = -rotation.coeffs();
  }

  *kindr =
      kindr::minimal::QuatTransformationTemplate<Scalar>(rotation, position);
}

// Convert a kindr::minimal::QuatTransformation to a 6 DoF tf2::Transform pose.
template <typename Scalar>
void poseKindrToTF(
    const kindr::minimal::QuatTransformationTemplate<Scalar>& kindr,
    tf2::Transform* tf_type) {
  transformKindrToTF(kindr, tf_type);
}

template <typename Scalar>
void poseTFToKindr(
    const tf2::Transform& tf_type,
    kindr::minimal::QuatTransformationTemplate<Scalar>* kindr) {
  transformTFToKindr(tf_type, kindr);
}

}  // namespace tf2

#endif  // MINKINDR_CONVERSIONS_KINDR_TF_H
