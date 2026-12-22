// Copyright 2026 Open Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: Open Robotics

#ifndef SENSOR_MSGS__POINT_CLOUD2_GENERIC_ITERATOR_HPP_
#define SENSOR_MSGS__POINT_CLOUD2_GENERIC_ITERATOR_HPP_

#include <span>
#include <string>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/visibility_control.h>  // NOLINT
#include <sensor_msgs/impl/expected.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace sensor_msgs
{

namespace impl
{

/**
 * \brief Base of a generic cloud iterator which can return the data in the raw type.
 * \tparam T Type of the value on which the child class will be templated.
 * \tparam TT Type of the value to be retrieved (same as T except for constness).
 * \tparam U Type of the raw data in PointCloud2 (only uchar and const uchar are supported).
 * \tparam C Type of the pointcloud to initialize from (const or not).
 * \tparam V The derived class (curiously recurring template pattern).
 */
template<typename T, typename TT, typename U, typename C, template<typename> class V>
class GenericCloudIteratorBase : public PointCloud2IteratorBase<T, TT, U, C, V>
{
public:
  /**
   * \param[in] cloud_msg The PointCloud2 to iterate upon.
   * \param[in] field_name The field to iterate upon. Packed color component names ("r", "g",
   *                       "b", "a") are resolved against a declared "rgb" or "rgba" field.
   */
  GenericCloudIteratorBase(C & cloud_msg, const std::string & field_name);

  /**
   * \brief Get the byte size of the field which this iterator iterates.
   * \return Size in bytes.
   */
  [[nodiscard]] size_t getFieldSize() const;

  /**
   * \brief Return the datatype of the field which this iterator iterates.
   * \return One of the sensor_msgs::msg::PointField datatype constants.
   */
  [[nodiscard]] uint8_t getFieldDatatype() const;

  /**
   * \brief Return the number of elements of the field which this iterator iterates.
   * \return Element count.
   */
  [[nodiscard]] uint32_t getFieldCount() const;

  /**
   * \brief Return a pointer to the raw data of this field. Only `getFieldSize()` bytes after
   * this pointer are valid.
   * \return The pointer.
   */
  [[nodiscard]] U * rawData() const;

protected:
  //! \brief The byte size of the field which this iterator iterates.
  size_t field_size_ = 0;
  //! \brief The datatype of the field which this iterator iterates.
  uint8_t field_datatype_ = 0;
  //! \brief The number of elements of the field which this iterator iterates.
  uint32_t field_count_ = 0;

private:
  static const sensor_msgs::msg::PointField * findField(
    const C & cloud_msg, const std::string & field_name);
};

}  // namespace impl

/**
 * \brief Generic const cloud iterator which can return the data in the raw type.
 */
template<typename ElementType = unsigned char>
class GenericCloudConstIterator
  : public impl::GenericCloudIteratorBase<
    ElementType, const ElementType, const unsigned char, const sensor_msgs::msg::PointCloud2,
    GenericCloudConstIterator>
{
  using Base = impl::GenericCloudIteratorBase<
    ElementType, const ElementType, const unsigned char, const sensor_msgs::msg::PointCloud2,
    GenericCloudConstIterator>;

public:
  /**
   * \param[in] cloud_msg The PointCloud2 to iterate upon.
   * \param[in] field_name The field to iterate upon.
   */
  GenericCloudConstIterator(
    const sensor_msgs::msg::PointCloud2 & cloud_msg,
    const std::string & field_name);

  /**
   * \brief Return the raw data converted to the given datatype. The datatype must match the
   * PointField datatype of the iterated field exactly. Returns a pointer to the first element
   * of the field.
   * \tparam D Type of the data the field should be converted to.
   * \return Pointer to the current raw data converted to the given datatype.
   * \throws std::runtime_error If D does not match the field datatype.
   * \see dataAsSpan() for access to the whole field.
   */
  template<typename D>
  [[nodiscard]] const D * dataAs() const;

  /**
   * \brief Return the whole field as a span of the given datatype (for fields with count > 1).
   * \tparam D Type of the field elements.
   * \return Span over the field elements of the current point.
   * \throws std::runtime_error If D does not match the field datatype.
   * \see dataAs() for fields with count == 1.
   */
  template<typename D>
  [[nodiscard]] std::span<const D> dataAsSpan() const;

private:
  template<typename D>
  void checkType() const;
};

/**
 * \brief Generic non-const cloud iterator which can return the data in the raw type.
 */
template<typename ElementType = unsigned char>
class GenericCloudIterator
  : public impl::GenericCloudIteratorBase<
    ElementType, ElementType, unsigned char, sensor_msgs::msg::PointCloud2, GenericCloudIterator>
{
  using Base = impl::GenericCloudIteratorBase<
    ElementType, ElementType, unsigned char, sensor_msgs::msg::PointCloud2, GenericCloudIterator>;

public:
  /**
   * \param[in] cloud_msg The PointCloud2 to iterate upon.
   * \param[in] field_name The field to iterate upon.
   */
  GenericCloudIterator(
    sensor_msgs::msg::PointCloud2 & cloud_msg,
    const std::string & field_name);

  /**
   * \brief Return the raw data converted to the given datatype. The datatype must match the
   * PointField datatype of the iterated field exactly. Returns a pointer to the first element
   * of the field.
   * \tparam D Type of the data the field should be converted to.
   * \return Pointer to the current raw data converted to the given datatype.
   * \throws std::runtime_error If D does not match the field datatype.
   * \see dataAsSpan() for access to the whole field.
   */
  template<typename D>
  [[nodiscard]] D * dataAs() const;

  /**
   * \brief Return the whole field as a span of the given datatype (for fields with count > 1).
   * \tparam D Type of the field elements.
   * \return Span over the field elements of the current point.
   * \throws std::runtime_error If D does not match the field datatype.
   * \see dataAs() for fields with count == 1.
   */
  template<typename D>
  [[nodiscard]] std::span<D> dataAsSpan() const;

  /**
   * \brief Copy all values of this field from another iterator.
   * \param otherIter The other iterator.
   * \throws std::runtime_error If the two fields have different definitions.
   */
  void copyData(const GenericCloudConstIterator<ElementType> & otherIter) const;

  /**
   * \brief Copy all values of this field from another iterator.
   * \param otherIter The other iterator.
   * \throws std::runtime_error If the two fields have different definitions.
   */
  void copyData(const GenericCloudIterator<ElementType> & otherIter) const;

private:
  template<typename D>
  void checkType() const;

  template<typename OtherIterator>
  void checkSameDefinition(const OtherIterator & otherIter) const;
};

//! Copy one field from a source cloud to a destination cloud.
SENSOR_MSGS_PUBLIC
tl::expected<void, std::string>
copyChannelData(
  const sensor_msgs::msg::PointCloud2 & in,
  sensor_msgs::msg::PointCloud2 & out,
  const std::string & field_name);

}  // namespace sensor_msgs

#include <sensor_msgs/impl/point_cloud2_generic_iterator.hpp> // NOLINT

#endif  // SENSOR_MSGS__POINT_CLOUD2_GENERIC_ITERATOR_HPP_
