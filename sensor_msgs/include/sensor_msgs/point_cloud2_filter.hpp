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

#ifndef SENSOR_MSGS__POINT_CLOUD2_FILTER_HPP_
#define SENSOR_MSGS__POINT_CLOUD2_FILTER_HPP_

#include <functional>
#include <string>

#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/impl/expected.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace sensor_msgs
{

using CloudFilter =
  std::function<bool(
      const PointCloud2ConstIterator<float> &,
      const PointCloud2ConstIterator<float> &,
      const PointCloud2ConstIterator<float> &,
      size_t)>;

/**
 * \brief Create a pointcloud that contains a subset of points of in_cloud defined by
 * the filter. The result is saved into out_cloud.
 * \param[in] in_cloud the cloud message to use
 * \param[out] out_cloud the cloud message to fill
 * \param[in] keep_organized whether to keep the organized structure of the cloud
 * \param[in] filter the filter to apply (a boolean lambda expression); the filter is passed the
 *                   iterators x_it, y_it, z_it and current point index i.
 *                   Points for which the filter is true are part of the final pointcloud.
 * \return Nothing on success or error.
 */
inline tl::expected<void, std::string> createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, sensor_msgs::msg::PointCloud2 & out_cloud,
  bool keep_organized, const CloudFilter & filter);

/**
 * \brief Create a pointcloud that contains a subset of points of in_cloud defined by
 * the filter. The result is saved into out_cloud.
 * \param[in] in_cloud the cloud message to use
 * \param[in] keep_organized whether to keep the organized structure of the cloud
 * \param[in] filter the filter to apply (a boolean lambda expression); the filter is passed the
 *                   iterators x_it, y_it, z_it and current point index i.
 *                   Points for which the filter is true are part of the final pointcloud.
 * \return Output cloud or error.
 */
inline tl::expected<sensor_msgs::msg::PointCloud2, std::string> createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, bool keep_organized, const CloudFilter & filter);

}  // namespace sensor_msgs

#include <sensor_msgs/impl/point_cloud2_filter.hpp> // NOLINT

#endif  // SENSOR_MSGS__POINT_CLOUD2_FILTER_HPP_
