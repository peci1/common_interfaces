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

#include <span>

#include <algorithm>
#include <cstdint>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_generic_iterator.hpp>
#include <sensor_msgs/point_cloud2_helpers.hpp>

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

PointCloud2 makeCloud()
{
  PointCloud2 cloud;
  cloud.width = 2;
  cloud.height = 1;
  cloud.point_step = 20;
  cloud.row_step = 40;
  cloud.data.resize(40);
  cloud.fields = {
    PointField(),
  };
  cloud.fields.front().name = "values";
  cloud.fields.front().offset = 0;
  cloud.fields.front().datatype = PointField::UINT32;
  cloud.fields.front().count = 4;
  return cloud;
}

//! Cloud with a single UINT32 field packed as rgb.
PointCloud2 makeRgbCloud()
{
  PointCloud2 cloud;
  cloud.width = 2;
  cloud.height = 1;
  cloud.point_step = 4;
  cloud.row_step = 8;
  cloud.data.resize(8);
  PointField rgb;
  rgb.name = "rgb";
  rgb.offset = 0;
  rgb.datatype = PointField::UINT32;
  rgb.count = 1;
  cloud.fields = {rgb};
  auto * data = reinterpret_cast<uint32_t *>(cloud.data.data());
  data[0] = 0x00AABBCCu;
  data[1] = 0x00DDEEFFu;
  return cloud;
}

}  // namespace

TEST(PointCloud2GenericIteratorTest, GenericIteratorDataTypeAndArrayAccess) {
  auto cloud = makeCloud();
  for (size_t point = 0; point < sensor_msgs::numPoints(cloud); ++point) {
    auto * values = reinterpret_cast<uint32_t *>(cloud.data.data() + point * cloud.point_step);
    values[0] = 10 + point;
    values[1] = 20 + point;
    values[2] = 30 + point;
    values[3] = 40 + point;
  }

  sensor_msgs::GenericCloudIterator<> iterator(cloud, "values");
  const auto * scalar = iterator.dataAs<uint32_t>();
  ASSERT_NE(scalar, nullptr);
  EXPECT_EQ(scalar[0], 10u);

  const auto span = iterator.dataAsSpan<uint32_t>();
  ASSERT_EQ(span.size(), 4u);
  EXPECT_EQ(span[0], 10u);

  EXPECT_THROW(static_cast<void>(iterator.dataAs<int32_t>()), std::runtime_error);
  EXPECT_THROW(static_cast<void>(iterator.dataAs<float>()), std::runtime_error);
  EXPECT_THROW(static_cast<void>(iterator.dataAsSpan<int64_t>()), std::runtime_error);
}

TEST(PointCloud2GenericIteratorTest, PackedRgbFieldAndComponents) {
  auto cloud = makeRgbCloud();
  // The packed field itself is accessible through its name.
  const sensor_msgs::GenericCloudConstIterator<> rgb_it(cloud, "rgb");
  EXPECT_EQ(rgb_it.getFieldSize(), 4u);
  EXPECT_EQ(rgb_it.getFieldCount(), 1u);
  EXPECT_EQ(rgb_it.getFieldDatatype(), PointField::UINT32);
  EXPECT_EQ(*rgb_it.dataAs<uint32_t>(), 0x00AABBCCu);

  // The component names resolve to the packed field and are reported as single elements
  // of the underlying datatype.
  const sensor_msgs::GenericCloudConstIterator<> red(cloud, "r");
  EXPECT_EQ(red.getFieldSize(), 4u);
  EXPECT_EQ(red.getFieldCount(), 1u);
  EXPECT_EQ(red.getFieldDatatype(), PointField::UINT32);
  EXPECT_EQ(red.dataAsSpan<uint32_t>().size(), 1u);

  // An unknown component name is still rejected.
  EXPECT_THROW(sensor_msgs::GenericCloudConstIterator<>(cloud, "q"), std::runtime_error);
}

TEST(PointCloud2GenericIteratorTest, MissingFieldThrows) {
  auto cloud = makeCloud();
  EXPECT_THROW(sensor_msgs::GenericCloudConstIterator<>(cloud, "missing"), std::runtime_error);
}

TEST(PointCloud2GenericIteratorTest, InvalidLayoutThrows) {
  auto cloud = makeCloud();
  cloud.point_step = 8;  // Smaller than the field it declares.
  EXPECT_THROW(sensor_msgs::GenericCloudConstIterator<>(cloud, "values"), std::runtime_error);
}

TEST(PointCloud2GenericIteratorTest, CopyChannelData) {
  auto in = makeCloud();
  auto out = makeCloud();
  for (size_t point = 0; point < sensor_msgs::numPoints(in); ++point) {
    auto * values = reinterpret_cast<uint32_t *>(in.data.data() + point * in.point_step);
    values[0] = static_cast<uint32_t>(point + 1);
    values[3] = static_cast<uint32_t>(point + 10);
  }

  const auto result = sensor_msgs::copyChannelData(in, out, "values");
  ASSERT_TRUE(result.has_value()) << (result ? "" : result.error());

  const auto * copied = reinterpret_cast<const uint32_t *>(out.data.data() + out.point_step);
  EXPECT_EQ(copied[0], 2u);
  EXPECT_EQ(copied[3], 11u);
}

TEST(PointCloud2GenericIteratorTest, CopyChannelDataRejectsMismatchedClouds) {
  auto in = makeCloud();
  auto out = makeCloud();
  sensor_msgs::getField(out, "values")->datatype = PointField::FLOAT32;
  EXPECT_FALSE(sensor_msgs::copyChannelData(in, out, "values").has_value());

  auto missing = makeCloud();
  missing.fields.erase(missing.fields.begin());
  EXPECT_FALSE(sensor_msgs::copyChannelData(in, missing, "values").has_value());

  auto too_small = makeCloud();
  too_small.width = 1;
  EXPECT_FALSE(sensor_msgs::copyChannelData(in, too_small, "values").has_value());
}
