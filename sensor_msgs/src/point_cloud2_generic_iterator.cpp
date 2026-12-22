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

#include <string>

#include <rcpputils/tl_expected/expected.hpp>
#include <sensor_msgs/point_cloud2_generic_iterator.hpp>
#include <sensor_msgs/point_cloud2_helpers.hpp>
#include <sensor_msgs/impl/expected.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace sensor_msgs
{

//! Copy one field from a source cloud to a destination cloud.
tl::expected<void, std::string>
copyChannelData(
  const sensor_msgs::msg::PointCloud2 & in,
  sensor_msgs::msg::PointCloud2 & out,
  const std::string & field_name)
{
  if (numPoints(out) < numPoints(in)) {
    return tl::make_unexpected(
      "Output cloud needs to be resized to fit the number of points of the input cloud.");
  }

  const auto * in_field = getField(in, field_name);
  auto * out_field = getField(out, field_name);
  if (in_field == nullptr) {
    return tl::make_unexpected("Field " + field_name + " does not exist.");
  }
  if (out_field == nullptr) {
    return tl::make_unexpected("Output cloud does not contain field " + field_name + ".");
  }
  if (*in_field != *out_field) {
    return tl::make_unexpected(
      "Field " + field_name + " has incompatible definitions in the input and output clouds.");
  }

  const auto in_layout = validatePointCloud2(in);
  if (!in_layout) {
    return tl::make_unexpected(in_layout.error());
  }
  const auto out_layout = validatePointCloud2(out);
  if (!out_layout) {
    return tl::make_unexpected(out_layout.error());
  }

  const auto span = fieldSpan(*in_field, in.point_step);
  if (!span) {
    return tl::make_unexpected(span.error());
  }

  GenericCloudConstIterator<> data_in(in, field_name);
  GenericCloudIterator<> data_out(out, field_name);
  for (; data_in != data_in.end(); ++data_in, ++data_out) {
    data_out.copyData(data_in);
  }
  return {};
}

}  // namespace sensor_msgs
