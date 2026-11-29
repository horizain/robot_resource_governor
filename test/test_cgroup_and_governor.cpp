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

#include "robot_resource_governor/core_api.hpp"

namespace
{

namespace fs = std::filesystem;

void write_text(const fs::path & p, const std::string & content)
{
  fs::create_directories(p.parent_path());
  std::ofstream ofs(p, std::ios::trunc);
  ofs << content;
}

std::string read_text(const fs::path & p)
{
  std::ifstream ifs(p);
  std::string line;
  std::getline(ifs, line);
  return line;
}

TEST(CgroupAndGovernorTest, MockSysfsAndCgroupEndToEnd)
{
  const fs::path base = fs::temp_directory_path() / "rrg_test_e2e";
  std::error_code ec;
  fs::remove_all(base, ec);

  const fs::path sys_cpu = base / "sys_cpu";
  const fs::path proc_dir = base / "proc";
  const fs::path therm_dir = base / "thermal";
  const fs::path cg_dir = base / "cgroup";

  // Mock RK3588: cpu0-3 little, cpu4-7 big
  for (int i = 0; i < 4; ++i) {
    write_text(sys_cpu / ("cpu" + std::to_string(i)) / "online", "1\n");
    write_text(sys_cpu / ("cpu" + std::to_string(i)) / "cpu_capacity", "400\n");
  }
  for (int i = 4; i < 8; ++i) {
    write_text(sys_cpu / ("cpu" + std::to_string(i)) / "online", "1\n");
    write_text(sys_cpu / ("cpu" + std::to_string(i)) / "cpu_capacity", "1024\n");
  }

  write_text(proc_dir / "stat", "cpu  100 0 50 850 0 0 0 0\n");
  write_text(therm_dir / "thermal_zone0" / "temp", "58000\n");

  // Mock scan_localizer process with main thread & sloc_global worker thread
  write_text(proc_dir / "4200" / "comm", "scan_localizer\n");
  write_text(proc_dir / "4200" / "status", "Name:\tscan_localizer\nVmRSS:\t65536 kB\n");
  write_text(proc_dir / "4200" / "task" / "4200" / "comm", "scan_localizer\n");
  write_text(
    proc_dir / "4200" / "task" / "4200" / "stat",
    "4200 (scan_localizer) S 1 1 1 0 -1 0 0 0 0 0 10 5 0 0\n");
  write_text(proc_dir / "4200" / "task" / "4201" / "comm", "sloc_global\n");
  write_text(
    proc_dir / "4200" / "task" / "4201" / "stat",
    "4201 (sloc_global) S 1 1 1 0 -1 0 0 0 0 0 2 1 0 0\n");

  rrg::GovernorConfig cfg;
  cfg.sysfs_cpu_root = sys_cpu.string();
  cfg.proc_root = proc_dir.string();
  cfg.thermal_root = therm_dir.string();
  cfg.cgroup_root = cg_dir.string();
  cfg.dry_run = false;

  rrg::ResourceGovernor gov(cfg);
  EXPECT_TRUE(gov.topology().heterogeneous);
  EXPECT_EQ(read_text(cg_dir / "rt" / "cpuset.cpus"), "4-7");
  EXPECT_EQ(read_text(cg_dir / "bg" / "cpuset.cpus"), "0-3");
  EXPECT_EQ(read_text(cg_dir / "bg" / "cpu.max"), "50000 100000");

  const auto st = gov.tick(1.0);
  EXPECT_EQ(st.state, rrg::GovernorState::kNormal);
  EXPECT_TRUE(st.cgroup_active);
  EXPECT_EQ(st.managed_threads, 2u);
  EXPECT_NEAR(st.max_temp_c, 58.0, 1e-6);
  EXPECT_EQ(read_text(cg_dir / "rt" / "cgroup.threads"), "4200");
  EXPECT_EQ(read_text(cg_dir / "bg" / "cgroup.threads"), "4201");

  fs::remove_all(base, ec);
}

}  // namespace
