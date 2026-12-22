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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_filter.hpp>
#include <sensor_msgs/point_cloud2_helpers.hpp>

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

sensor_msgs::msg::PointField makeField(
  const std::string & name, uint8_t datatype, uint32_t offset, uint32_t count = 1)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.datatype = datatype;
  field.offset = offset;
  field.count = count;
  return field;
}

//! Organized 2x2 cloud with x, y, z (FLOAT32) and an extra intensity field.
PointCloud2 makeOrganizedCloud(uint32_t row_step = 32)
{
  PointCloud2 cloud;
  cloud.height = 2;
  cloud.width = 2;
  cloud.fields = {
    makeField("x", PointField::FLOAT32, 0),
    makeField("y", PointField::FLOAT32, 4),
    makeField("z", PointField::FLOAT32, 8),
    makeField("intensity", PointField::FLOAT32, 12),
  };
  cloud.point_step = 16;
  cloud.row_step = row_step;
  cloud.data.resize(row_step * cloud.height);
  const float xs[4] = {0.f, 1.f, 2.f, 3.f};
  for (size_t point = 0; point < 4; ++point) {
    auto * data = reinterpret_cast<float *>(
      cloud.data.data() + (point / 2) * row_step + (point % 2) * cloud.point_step);
    data[0] = xs[point];
    data[1] = static_cast<float>(point);
    data[2] = static_cast<float>(2 * point);
    data[3] = 100.f + static_cast<float>(point);
  }
  cloud.is_dense = true;
  return cloud;
}

const float * floatAt(const PointCloud2 & cloud, size_t point)
{
  const size_t offset = (point / 2) * cloud.row_step + (point % 2) * cloud.point_step;
  return reinterpret_cast<const float *>(cloud.data.data() + offset);
}

const sensor_msgs::CloudFilter keepPositiveX =
  [](const auto & x_it, const auto &, const auto &, size_t) {return *x_it > 0.5f;};

const sensor_msgs::CloudFilter keepNothing =
  [](const auto &, const auto &, const auto &, size_t) {return false;};

const sensor_msgs::CloudFilter keepAll =
  [](const auto &, const auto &, const auto &, size_t) {return true;};

}  // namespace

TEST(PointCloud2FilterTest, UnorganizedOutputCompactsPoints) {
  const auto in = makeOrganizedCloud();
  const auto out_result = sensor_msgs::createFilteredCloud(in, false, keepPositiveX);
  ASSERT_TRUE(out_result.has_value()) << (out_result ? "" : out_result.error());
  const auto & out = *out_result;

  EXPECT_EQ(out.height, 1u);
  EXPECT_EQ(out.width, 3u);
  EXPECT_EQ(out.point_step, in.point_step);
  EXPECT_EQ(out.row_step, 3u * in.point_step);
  EXPECT_EQ(out.fields.size(), in.fields.size());
  EXPECT_EQ(out.data.size(), 3u * in.point_step);

  // The kept points are the three with x > 0.5, in their original order.
  for (size_t point = 0; point < 3; ++point) {
    const auto * data = reinterpret_cast<const float *>(out.data.data() + point * out.point_step);
    EXPECT_EQ(data[0], static_cast<float>(point + 1));
    EXPECT_EQ(data[3], 101.f + static_cast<float>(point));
  }
}

TEST(PointCloud2FilterTest, OrganizedOutputKeepsStructureAndInvalidatesFilteredPoints) {
  const auto in = makeOrganizedCloud();
  const auto out_result = sensor_msgs::createFilteredCloud(in, true, keepPositiveX);
  ASSERT_TRUE(out_result.has_value()) << (out_result ? "" : out_result.error());
  const auto & out = *out_result;

  EXPECT_EQ(out.height, 2u);
  EXPECT_EQ(out.width, 2u);
  EXPECT_EQ(out.row_step, in.row_step);
  EXPECT_EQ(out.data.size(), in.data.size());
  EXPECT_FALSE(out.is_dense);

  // The filtered-out point (x == 0) has NaN coordinates but keeps its intensity.
  const auto * filtered = floatAt(out, 0);
  EXPECT_TRUE(std::isnan(filtered[0]));
  EXPECT_TRUE(std::isnan(filtered[1]));
  EXPECT_TRUE(std::isnan(filtered[2]));
  EXPECT_EQ(filtered[3], 100.f);

  // The kept points are untouched.
  const auto * kept = floatAt(out, 1);
  EXPECT_EQ(kept[0], 1.f);
  EXPECT_EQ(kept[3], 101.f);
}

TEST(PointCloud2FilterTest, UnorganizedOutputHandlesPaddedRows) {
  // Row step padded with 8 bytes per row.
  const auto in = makeOrganizedCloud(40);
  const auto out_result = sensor_msgs::createFilteredCloud(in, false, keepPositiveX);

  // Due to a bug in PointCloud2ConstIterator, row-padded clouds are not yet supported.
  // TODO(peci1): When that bug is fixed, the next line should be deleted and the rest shold be
  //              uncommented.
  EXPECT_FALSE(out_result.has_value()) << "row-padded cloud is accepted";

  // ASSERT_TRUE(out_result.has_value()) << (out_result ? "" : out_result.error());
  // const auto & out = *out_result;
  //
  // ASSERT_EQ(out.width, 3u);
  // ASSERT_EQ(out.data.size(), 3u * in.point_step);
  // for (size_t point = 0; point < 3; ++point) {
  //   const auto * data =
  //     reinterpret_cast<const float *>(out.data.data() + point * out.point_step);
  //   EXPECT_EQ(data[0], static_cast<float>(point + 1));
  // }
}

TEST(PointCloud2FilterTest, FilteringAllPointsProducesEmptyCloud) {
  const auto in = makeOrganizedCloud();
  const auto out_result = sensor_msgs::createFilteredCloud(in, false, keepNothing);
  ASSERT_TRUE(out_result.has_value()) << (out_result ? "" : out_result.error());
  const auto & out = *out_result;

  EXPECT_EQ(out.height, 1u);
  EXPECT_EQ(out.width, 0u);
  EXPECT_EQ(out.row_step, 0u);
  EXPECT_TRUE(out.data.empty());
  // The result must still be a valid empty cloud.
  EXPECT_TRUE(sensor_msgs::validatePointCloud2(out).has_value());
}

TEST(PointCloud2FilterTest, OrganizedOutputWithoutFilteredPointsStaysDense) {
  const auto in = makeOrganizedCloud();
  const auto out_result = sensor_msgs::createFilteredCloud(in, true, keepAll);
  ASSERT_TRUE(out_result.has_value()) << (out_result ? "" : out_result.error());
  EXPECT_TRUE(out_result->is_dense);
  EXPECT_EQ(out_result->data, in.data);
}

TEST(PointCloud2FilterTest, UnorganizedOutputPreservesInputDensityFlag) {
  auto in = makeOrganizedCloud();
  in.is_dense = false;
  const auto out_result = sensor_msgs::createFilteredCloud(in, false, keepAll);
  ASSERT_TRUE(out_result.has_value()) << (out_result ? "" : out_result.error());
  // The kept points are copied verbatim, so the density flag must not claim more than the input.
  EXPECT_FALSE(out_result->is_dense);
}

TEST(PointCloud2FilterTest, FillsProvidedOutputCloud) {
  const auto in = makeOrganizedCloud();
  PointCloud2 out;
  const auto result = sensor_msgs::createFilteredCloud(in, out, false, keepPositiveX);
  ASSERT_TRUE(result.has_value()) << (result ? "" : result.error());
  EXPECT_EQ(out.width, 3u);
  EXPECT_EQ(out.height, 1u);
  EXPECT_FALSE(out.data.empty());
}

TEST(PointCloud2FilterTest, RejectsNonEmptyOutputCloud) {
  const auto in = makeOrganizedCloud();
  PointCloud2 out;
  out.data.resize(16);
  const auto result = sensor_msgs::createFilteredCloud(in, out, false, keepPositiveX);
  EXPECT_FALSE(result.has_value());
}

TEST(PointCloud2FilterTest, RejectsCloudWithoutXyz) {
  auto in = makeOrganizedCloud();
  in.fields.erase(
    std::remove_if(
      in.fields.begin(), in.fields.end(),
      [](const auto & field) {return field.name == "z";}),
    in.fields.end());
  const auto result = sensor_msgs::createFilteredCloud(in, false, keepPositiveX);
  EXPECT_FALSE(result.has_value());
}

TEST(PointCloud2FilterTest, RejectsNonFloat32Xyz) {
  auto in = makeOrganizedCloud();
  sensor_msgs::getField(in, "x")->datatype = PointField::FLOAT64;
  const auto result = sensor_msgs::createFilteredCloud(in, false, keepPositiveX);
  EXPECT_FALSE(result.has_value());
}

TEST(PointCloud2FilterTest, RejectsInvalidInputLayout) {
  auto in = makeOrganizedCloud();
  in.data.resize(8);  // Smaller than the declared layout.
  const auto result = sensor_msgs::createFilteredCloud(in, false, keepPositiveX);
  EXPECT_FALSE(result.has_value());
}

TEST(PointCloud2FilterTest, SecondOverloadCopiesMetadata) {
  auto in = makeOrganizedCloud();
  in.header.frame_id = "map";
  in.is_dense = true;
  const auto result = sensor_msgs::createFilteredCloud(in, false, keepAll);
  ASSERT_TRUE(result.has_value()) << (result ? "" : result.error());
  EXPECT_EQ(result->header.frame_id, "map");
  EXPECT_TRUE(result->is_dense);
  EXPECT_EQ(result->fields, in.fields);
  EXPECT_EQ(result->point_step, in.point_step);
}

TEST(PointCloud2FilterTest, SecondOverloadPropagatesErrors) {
  auto in = makeOrganizedCloud();
  in.data.resize(8);
  const auto result = sensor_msgs::createFilteredCloud(in, false, keepPositiveX);
  EXPECT_FALSE(result.has_value());
}
