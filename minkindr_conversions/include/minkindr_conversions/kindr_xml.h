#ifndef MINKINDR_CONVERSIONS_KINDR_XML_H
#define MINKINDR_CONVERSIONS_KINDR_XML_H

#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <glog/logging.h>
#include <kindr/minimal/quat-transformation.h>

namespace kindr {
namespace minimal {

// Convert a flattened 4x4 row-major homogeneous transformation matrix
// (e.g. from a ROS 2 double_array parameter) to a
// kindr::minimal::QuatTransformation.
template <typename Scalar>
void matrixVectorToKindr(
    const std::vector<double>& matrix_vec,
    kindr::minimal::QuatTransformationTemplate<Scalar>* kindr) {
  if (kindr == nullptr) {
    LOG(ERROR) << "Null pointer given";
    return;
  }
  if (matrix_vec.size() != 16) {
    LOG(ERROR) << "Matrix vector has " << matrix_vec.size()
               << " elements; expected 16 (row-major 4x4).";
    return;
  }

  typename kindr::minimal::QuatTransformationTemplate<Scalar>::RotationMatrix
      temp_rot_matrix;
  typename kindr::minimal::QuatTransformationTemplate<Scalar>::Position
      temp_translation;

  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      temp_rot_matrix(i, j) = static_cast<Scalar>(matrix_vec[i * 4 + j]);
    }
    temp_translation(i) = static_cast<Scalar>(matrix_vec[i * 4 + 3]);
  }

  // Renormalize rotation to correct for rounding error when YAML was written.
  kindr::minimal::RotationQuaternionTemplate<Scalar> temp_rot_quat =
      kindr::minimal::RotationQuaternionTemplate<
          Scalar>::constructAndRenormalize(temp_rot_matrix);

  *kindr = kindr::minimal::QuatTransformationTemplate<Scalar>(
      temp_rot_quat, temp_translation);
}

}  // namespace minimal
}  // namespace kindr

#endif  // MINKINDR_CONVERSIONS_KINDR_XML_H
