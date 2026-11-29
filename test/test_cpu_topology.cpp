// Copyright 2026 ruijianding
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

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "robot_resource_governor/cpu_topology.hpp"

namespace
{

namespace fs = std::filesystem;

void write_file(const fs::path & p, const std::string & content)
{
  fs::create_directories(p.parent_path());
  std::ofstream ofs(p, std::ios::trunc);
  ofs << content << "\n";
}

TEST(CpuTopologyTest, DetectsRk3399BigLittleFromCapacity)
{
  const fs::path root = fs::temp_directory_path() / "rrg_test_rk3399";
  std::error_code ec;
  fs::remove_all(root, ec);

  // RK3399: cpu0-3 A53 (capacity 446), cpu4-5 A72 (capacity 1024)
  for (int i = 0; i < 4; ++i) {
    write_file(root / ("cpu" + std::to_string(i)) / "online", "1");
    write_file(root / ("cpu" + std::to_string(i)) / "cpu_capacity", "446");
  }
  for (int i = 4; i < 6; ++i) {
    write_file(root / ("cpu" + std::to_string(i)) / "online", "1");
    write_file(root / ("cpu" + std::to_string(i)) / "cpu_capacity", "1024");
  }

  const auto topo = rrg::detect_cpu_topology(root.string());
  EXPECT_TRUE(topo.heterogeneous);
  EXPECT_EQ(topo.big_cores, (std::vector<int>{4, 5}));
  EXPECT_EQ(topo.little_cores, (std::vector<int>{0, 1, 2, 3}));
  EXPECT_EQ(topo.cores_for_role(rrg::WorkloadRole::kRealtime), (std::vector<int>{4, 5}));
  EXPECT_EQ(topo.cores_for_role(rrg::WorkloadRole::kBackground), (std::vector<int>{0, 1, 2, 3}));
  EXPECT_EQ(rrg::CpuTopology::format_cpuset(topo.little_cores), "0-3");
  EXPECT_EQ(rrg::CpuTopology::format_cpuset(topo.big_cores), "4-5");

  fs::remove_all(root, ec);
}

TEST(CpuTopologyTest, HomogeneousQuadCoreSplitsBgCore)
{
  const fs::path root = fs::temp_directory_path() / "rrg_test_rpi4";
  std::error_code ec;
  fs::remove_all(root, ec);

  for (int i = 0; i < 4; ++i) {
    write_file(root / ("cpu" + std::to_string(i)) / "online", "1");
    write_file(root / ("cpu" + std::to_string(i)) / "cpufreq" / "cpuinfo_max_freq", "1500000");
  }

  const auto topo = rrg::detect_cpu_topology(root.string());
  EXPECT_FALSE(topo.heterogeneous);
  EXPECT_EQ(topo.cores_for_role(rrg::WorkloadRole::kRealtime), (std::vector<int>{0, 1, 2}));
  EXPECT_EQ(topo.cores_for_role(rrg::WorkloadRole::kBackground), (std::vector<int>{3}));
  EXPECT_EQ(rrg::CpuTopology::format_cpuset({0, 2, 3, 5}), "0,2-3,5");

  fs::remove_all(root, ec);
}

}  // namespace
