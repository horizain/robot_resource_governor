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

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>

#include "robot_resource_governor/core_api.hpp"

namespace
{

std::atomic<bool> g_stop{false};

void handle_signal([[maybe_unused]] int sig)
{
  g_stop.store(true);
}

}  // namespace

int main(int argc, char ** argv)
{
  rrg::GovernorConfig cfg;
  bool once = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--dry-run") {
      cfg.dry_run = true;
    } else if (arg == "--once") {
      once = true;
    } else if (arg == "--cgroup-root" && i + 1 < argc) {
      cfg.cgroup_root = argv[++i];
    } else if (arg == "--interval-ms" && i + 1 < argc) {
      cfg.interval_ms = std::stoi(argv[++i]);
    }
  }

  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  rrg::ResourceGovernor gov(cfg);
  const auto & topo = gov.topology();
  std::cout << "[robot_resource_governor] cores="
            << rrg::CpuTopology::format_cpuset(topo.all_online)
            << " heterogeneous=" << (topo.heterogeneous ? "true" : "false")
            << " big=" << rrg::CpuTopology::format_cpuset(topo.big_cores)
            << " little=" << rrg::CpuTopology::format_cpuset(topo.little_cores)
            << "\n";

  while (!g_stop.load()) {
    const double now_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    const auto st = gov.tick(now_s);
    std::cout << "[rrg] state=" << rrg::governor_state_name(st.state)
              << " cpu=" << st.system_cpu_pct << "%"
              << " temp=" << (st.temp_valid ? std::to_string(st.max_temp_c) : "n/a")
              << " bg_max=" << st.bg_cpu_max_pct << "%"
              << " threads=" << st.managed_threads
              << " anomalies=" << st.anomalies.size()
              << "\n";
    if (once) {break;}
    std::this_thread::sleep_for(std::chrono::milliseconds(cfg.interval_ms));
  }
  return 0;
}
