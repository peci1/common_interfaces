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

#ifndef SENSOR_MSGS__IMPL__POINT_CLOUD2_FILTER_HPP_
#define SENSOR_MSGS__IMPL__POINT_CLOUD2_FILTER_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cstddef>
#include <limits>
#include <string>

#include <sensor_msgs/point_cloud2_helpers.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/impl/expected.hpp>

namespace sensor_msgs
{

inline tl::expected<void, std::string> createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, sensor_msgs::msg::PointCloud2 & out_cloud,
  const bool keep_organized, const CloudFilter & filter)
{
  const auto maybe_in_layout = validatePointCloud2(in_cloud);
  if (!maybe_in_layout) {
    return tl::make_unexpected(maybe_in_layout.error());
  }

  if (!out_cloud.data.empty()) {
    return tl::make_unexpected("Output cloud is not empty");
  }

  // There is a bug in PointCloud2ConstIterator - it doesn't handle row-padded clouds.
  // TODO(peci1): remove this check when PointCloud2ConstIterator is fixed.
  if (maybe_in_layout->unpadded_row_step != in_cloud.row_step) {
    return tl::make_unexpected("Row-padded clouds are not yet supported");
  }

  for (const char * name : {"x", "y", "z"}) {
    if (!hasField(in_cloud, name)) {
      return tl::make_unexpected(
        "Cannot filter points from a point cloud without x, y, and z fields.");
    }
    const auto & field = *getField(in_cloud, name);
    // we assume x, y, z are FLOAT32 channels, so verify that.
    if (field.datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      static_cast<uint64_t>(field.offset) + 4 > in_cloud.point_step)
    {
      return tl::make_unexpected(
        std::string("Field ") + name +
        " is not a FLOAT32 field inside the point step. Cannot use it for filtering.");
    }
  }

  const auto inputIsOrganized = in_cloud.height > 1;
  const auto outIsOrganized = keep_organized && inputIsOrganized;

  copyCloudMetadata(out_cloud, in_cloud);
  out_cloud.height = outIsOrganized ? in_cloud.height : 1;
  out_cloud.width = outIsOrganized ? in_cloud.width : 0;
  try {
    out_cloud.data.reserve(in_cloud.data.size());
  } catch (const std::exception & e) {
    return tl::make_unexpected(e.what());
  }

  PointCloud2ConstIterator<float> x_it(in_cloud, "x");
  PointCloud2ConstIterator<float> y_it(in_cloud, "y");
  PointCloud2ConstIterator<float> z_it(in_cloud, "z");
  const auto numPoints = maybe_in_layout->declared_points;

  if (!outIsOrganized) {
    for (size_t i = 0; i < numPoints; ++i, ++x_it, ++y_it, ++z_it) {
      if (filter(x_it, y_it, z_it, i)) {
        const size_t from =
          (i / in_cloud.width) * in_cloud.row_step + (i % in_cloud.width) * in_cloud.point_step;
        const size_t to = from + in_cloud.point_step;
        try {
          out_cloud.data.insert(
            out_cloud.data.end(), in_cloud.data.begin() + from, in_cloud.data.begin() + to);
        } catch (const std::exception & e) {
          return tl::make_unexpected(e.what());
        }
        out_cloud.width++;
      }
    }
    out_cloud.row_step = out_cloud.width * out_cloud.point_step;
  } else {
    try {
      out_cloud.data.insert(out_cloud.data.end(), in_cloud.data.begin(), in_cloud.data.end());
    } catch (const std::exception & e) {
      return tl::make_unexpected(e.what());
    }
    PointCloud2Iterator<float> x_out_it(out_cloud, "x");
    PointCloud2Iterator<float> y_out_it(out_cloud, "y");
    PointCloud2Iterator<float> z_out_it(out_cloud, "z");
    constexpr auto invalidValue = std::numeric_limits<float>::quiet_NaN();
    for (size_t i = 0; i < numPoints;
      ++i, ++x_it, ++y_it, ++z_it, ++x_out_it, ++y_out_it, ++z_out_it)
    {
      if (!filter(x_it, y_it, z_it, i)) {
        *x_out_it = *y_out_it = *z_out_it = invalidValue;
        out_cloud.is_dense = false;
      }
    }
  }
  return {};
}

inline tl::expected<sensor_msgs::msg::PointCloud2, std::string> createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, bool keep_organized, const CloudFilter & filter)
{
  sensor_msgs::msg::PointCloud2 out_cloud;
  const auto res = createFilteredCloud(in_cloud, out_cloud, keep_organized, filter);
  if (!res) {
    return tl::make_unexpected(res.error());
  }
  return out_cloud;
}
}  // namespace sensor_msgs

#endif  // SENSOR_MSGS__IMPL__POINT_CLOUD2_FILTER_HPP_
