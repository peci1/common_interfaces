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

#ifndef SENSOR_MSGS__IMPL__POINT_CLOUD2_GENERIC_ITERATOR_HPP_
#define SENSOR_MSGS__IMPL__POINT_CLOUD2_GENERIC_ITERATOR_HPP_

#include <span>

#include <cstdint>
#include <cstring>

#include <algorithm>
#include <stdexcept>
#include <string>

#include <sensor_msgs/point_cloud2_helpers.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/point_field_conversion.hpp>
#include <sensor_msgs/impl/expected.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace sensor_msgs
{

namespace impl
{

template<typename T, typename TT, typename U, typename C, template<typename> class V>
GenericCloudIteratorBase<T, TT, U, C, V>::GenericCloudIteratorBase(
  C & cloud_msg, const std::string & field_name)
: impl::PointCloud2IteratorBase<T, TT, U, C, V>(cloud_msg, field_name)
{
  const auto * field = findField(cloud_msg, field_name);
  if (field == nullptr) {
    throw std::runtime_error("Field " + field_name + " does not exist");
  }

  const auto field_size = fieldSpan(*field, cloud_msg.point_step);
  if (!field_size) {
    throw std::runtime_error(field_size.error());
  }
  field_datatype_ = field->datatype;
  if (field->name != field_name) {
    // Packed color components are accessed as a single element of the underlying field datatype.
    const auto element_size = sizeOfPointFieldType(field->datatype);
    if (!element_size) {
      throw std::runtime_error(element_size.error());
    }
    field_count_ = 1;
    field_size_ = static_cast<size_t>(*element_size);
  } else {
    field_count_ = field->count;
    field_size_ = field_size->size;
  }
}

template<typename T, typename TT, typename U, typename C, template<typename> class V>
[[nodiscard]] size_t GenericCloudIteratorBase<T, TT, U, C, V>::getFieldSize() const
{
  return field_size_;
}

template<typename T, typename TT, typename U, typename C, template<typename> class V>
[[nodiscard]] uint8_t GenericCloudIteratorBase<T, TT, U, C, V>::getFieldDatatype() const
{
  return field_datatype_;
}

template<typename T, typename TT, typename U, typename C, template<typename> class V>
[[nodiscard]] uint32_t GenericCloudIteratorBase<T, TT, U, C, V>::getFieldCount() const
{
  return field_count_;
}

template<typename T, typename TT, typename U, typename C, template<typename> class V>
[[nodiscard]] U * GenericCloudIteratorBase<T, TT, U, C, V>::rawData() const
{
  return this->template PointCloud2IteratorBase<T, TT, U, C, V>::rawData();
}

template<typename T, typename TT, typename U, typename C, template<typename> class V>
const sensor_msgs::msg::PointField * GenericCloudIteratorBase<T, TT, U, C, V>::findField(
  const C & cloud_msg, const std::string & field_name)
{
  const auto iter = std::find_if(
    cloud_msg.fields.begin(), cloud_msg.fields.end(),
    [&field_name](const sensor_msgs::msg::PointField & field) {
      return field.name == field_name;
    });
  if (iter != cloud_msg.fields.end()) {
    return &(*iter);
  }
  // Handle the special case of r, g, b, a packed inside an rgb or rgba field.
  if (field_name == "r" || field_name == "g" || field_name == "b" || field_name == "a") {
    for (const auto & field : cloud_msg.fields) {
      if (field.name == "rgb" || field.name == "rgba") {
        return &field;
      }
    }
  }
  return nullptr;
}

}  // namespace impl

template<typename ElementType>
GenericCloudConstIterator<ElementType>::GenericCloudConstIterator(
  const sensor_msgs::msg::PointCloud2 & cloud_msg,
  const std::string & field_name)
: Base(cloud_msg, field_name)
{
}

template<typename ElementType>
template<typename D>
[[nodiscard]] const D * GenericCloudConstIterator<ElementType>::dataAs() const
{
  checkType<D>();
  return reinterpret_cast<const D *>(this->rawData());
}

template<typename ElementType>
template<typename D>
[[nodiscard]] std::span<const D> GenericCloudConstIterator<ElementType>::dataAsSpan() const
{
  checkType<D>();
  return std::span<const D>(
    reinterpret_cast<const D *>(this->rawData()), this->getFieldCount());
}

template<typename ElementType>
template<typename D>
void GenericCloudConstIterator<ElementType>::checkType() const
{
  constexpr auto expected_datatype = typeAsPointFieldType<D>::value;
  if (expected_datatype != this->getFieldDatatype()) {
    throw std::runtime_error("Requested type does not match the PointField datatype.");
  }
  if (sizeof(D) != this->getFieldSize() / this->getFieldCount()) {
    throw std::runtime_error("Requested type does not match the PointField element size.");
  }
}

template<typename ElementType>
GenericCloudIterator<ElementType>::GenericCloudIterator(
  sensor_msgs::msg::PointCloud2 & cloud_msg,
  const std::string & field_name)
: Base(cloud_msg, field_name)
{
}

template<typename ElementType>
template<typename D>
[[nodiscard]] D * GenericCloudIterator<ElementType>::dataAs() const
{
  checkType<D>();
  return reinterpret_cast<D *>(this->rawData());
}

template<typename ElementType>
template<typename D>
[[nodiscard]] std::span<D> GenericCloudIterator<ElementType>::dataAsSpan() const
{
  checkType<D>();
  return std::span<D>(reinterpret_cast<D *>(this->rawData()), this->getFieldCount());
}

template<typename ElementType>
void GenericCloudIterator<ElementType>::copyData(
  const GenericCloudConstIterator<ElementType> & otherIter) const
{
  checkSameDefinition(otherIter);
  std::memcpy(this->rawData(), otherIter.rawData(), this->getFieldSize());
}

template<typename ElementType>
void GenericCloudIterator<ElementType>::copyData(
  const GenericCloudIterator<ElementType> & otherIter) const
{
  checkSameDefinition(otherIter);
  std::memcpy(this->rawData(), otherIter.rawData(), this->getFieldSize());
}

template<typename ElementType>
template<typename D>
void GenericCloudIterator<ElementType>::checkType() const
{
  constexpr auto expected_datatype = typeAsPointFieldType<D>::value;
  if (expected_datatype != this->getFieldDatatype()) {
    throw std::runtime_error("Requested type does not match the PointField datatype.");
  }
  if (sizeof(D) != this->getFieldSize() / this->getFieldCount()) {
    throw std::runtime_error("Requested type does not match the PointField element size.");
  }
}

template<typename ElementType>
template<typename OtherIterator>
void GenericCloudIterator<ElementType>::checkSameDefinition(const OtherIterator & otherIter) const
{
  if (this->getFieldDatatype() != otherIter.getFieldDatatype() ||
    this->getFieldCount() != otherIter.getFieldCount() ||
    this->getFieldSize() != otherIter.getFieldSize())
  {
    throw std::runtime_error("Cannot copy fields with different definitions.");
  }
}

}  // namespace sensor_msgs

#endif  // SENSOR_MSGS__IMPL__POINT_CLOUD2_GENERIC_ITERATOR_HPP_
