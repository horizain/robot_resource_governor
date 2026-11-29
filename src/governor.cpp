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

#include "robot_resource_governor/governor.hpp"

#include <chrono>
#include <utility>

namespace rrg
{

ResourceGovernor::ResourceGovernor(GovernorConfig cfg)
: cfg_(std::move(cfg)),
  topo_(detect_cpu_topology(cfg_.sysfs_cpu_root)),
  monitor_(cfg_.proc_root, cfg_.thermal_root),
  cgroup_(cfg_.cgroup_root, cfg_.dry_run),
  policy_(cfg_.policy)
{
  apply_pool_configs(cfg_.policy.bg_cpu_max_normal_pct);
}

ResourceGovernor::~ResourceGovernor()
{
  stop();
}

void ResourceGovernor::set_shed_callback(ShedCallback cb)
{
  std::lock_guard<std::mutex> lk(mtx_);
  shed_cb_ = std::move(cb);
}

void ResourceGovernor::apply_pool_configs(int bg_cpu_max_pct)
{
  if (bg_cpu_max_pct == last_bg_pct_) {return;}
  last_bg_pct_ = bg_cpu_max_pct;

  PoolLimits rt;
  rt.cpus = topo_.cores_for_role(WorkloadRole::kRealtime);
  rt.cpu_weight = 1000;
  rt.cpu_max_pct = 0;  // 关键实时链路绝不硬限流
  cgroup_.configure_pool(WorkloadRole::kRealtime, rt);

  PoolLimits nav;
  nav.cpus = topo_.cores_for_role(WorkloadRole::kNavigation);
  nav.cpu_weight = 300;
  nav.cpu_max_pct = 0;
  cgroup_.configure_pool(WorkloadRole::kNavigation, nav);

  PoolLimits bg;
  bg.cpus = topo_.cores_for_role(WorkloadRole::kBackground);
  bg.cpu_weight = 50;
  bg.cpu_max_pct = bg_cpu_max_pct;
  cgroup_.configure_pool(WorkloadRole::kBackground, bg);
}

const ThreadRule * ResourceGovernor::match_rule(
  const std::string & proc_comm, const std::string & thread_comm) const
{
  // 优先匹配更精确的线程名（如 sloc_global 优先于父进程 scan_localizer）
  for (const auto & r : cfg_.rules) {
    if (!r.pattern.empty() && thread_comm.find(r.pattern) != std::string::npos) {
      return &r;
    }
  }
  for (const auto & r : cfg_.rules) {
    if (!r.pattern.empty() && proc_comm.find(r.pattern) != std::string::npos) {
      return &r;
    }
  }
  return nullptr;
}

GovernorStatus ResourceGovernor::tick(double now_s)
{
  std::vector<std::string> patterns;
  patterns.reserve(cfg_.rules.size());
  for (const auto & r : cfg_.rules) {
    patterns.push_back(r.pattern);
  }

  const SystemSnapshot snap = monitor_.sample(now_s, patterns);
  const PolicyDecision dec = policy_.evaluate(snap);

  if (dec.bg_cpu_max_pct != last_bg_pct_) {
    apply_pool_configs(dec.bg_cpu_max_pct);
  }

  std::size_t managed = 0;
  for (const auto & proc : snap.processes) {
    for (const auto & th : proc.threads) {
      const ThreadRule * rule = match_rule(proc.comm, th.thread_comm);
      if (rule == nullptr) {continue;}
      ++managed;
      // 仅对新发现或角色变更的线程执行一次绑核，绝不每周期重复迁核打穿缓存
      auto it = pinned_tids_.find(th.tid);
      if (it == pinned_tids_.end() || it->second != rule->role) {
        const auto cpus = topo_.cores_for_role(rule->role);
        cgroup_.apply_thread(th.tid, rule->role, cpus, rule->nice_value);
        pinned_tids_[th.tid] = rule->role;
      }
    }
  }

  GovernorStatus st;
  st.stamp_s = now_s;
  st.state = dec.state;
  st.system_cpu_pct = snap.system_cpu_pct;
  st.max_temp_c = snap.max_temp_c;
  st.temp_valid = snap.temp_valid;
  st.bg_cpu_max_pct = dec.bg_cpu_max_pct;
  st.shed_level = dec.shed_level;
  st.cgroup_active = cgroup_.cgroup_available();
  st.managed_threads = managed;
  st.anomalies = dec.anomalies;

  ShedCallback cb;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    last_status_ = st;
    if (dec.state_changed) {cb = shed_cb_;}
  }
  if (cb) {
    cb(dec.shed_level, dec.state);
  }
  return st;
}

void ResourceGovernor::run_loop()
{
  const int sleep_ms = (cfg_.interval_ms > 100) ? cfg_.interval_ms : 1000;
  while (running_.load()) {
    const double now_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
    (void)tick(now_s);
    for (int waited = 0; waited < sleep_ms && running_.load(); waited += 50) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
}

void ResourceGovernor::start()
{
  if (running_.exchange(true)) {return;}
  worker_ = std::thread(&ResourceGovernor::run_loop, this);
}

void ResourceGovernor::stop()
{
  if (!running_.exchange(false)) {return;}
  if (worker_.joinable()) {
    worker_.join();
  }
}

GovernorStatus ResourceGovernor::last_status() const
{
  std::lock_guard<std::mutex> lk(mtx_);
  return last_status_;
}

}  // namespace rrg
