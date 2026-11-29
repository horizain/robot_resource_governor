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

#include "robot_resource_governor/policy_engine.hpp"

namespace
{

TEST(PolicyEngineTest, HysteresisPreventsThrashingAndRecoversCleanly)
{
  rrg::PolicyConfig cfg;
  cfg.temp_high_c = 80.0;
  cfg.temp_low_c = 72.0;
  cfg.enter_hold_s = 5.0;
  cfg.exit_hold_s = 10.0;
  rrg::PolicyEngine eng(cfg);

  // Brief 3s thermal spike must NOT trigger throttle
  for (int t = 0; t <= 3; ++t) {
    rrg::SystemSnapshot s;
    s.stamp_s = static_cast<double>(t);
    s.temp_valid = true;
    s.max_temp_c = 83.0;
    s.system_cpu_pct = 50.0;
    const auto d = eng.evaluate(s);
    EXPECT_EQ(d.state, rrg::GovernorState::kNormal);
  }

  // Sustained >= 5s enters THERMAL_THROTTLE
  rrg::SystemSnapshot s_hi;
  s_hi.stamp_s = 5.5;
  s_hi.temp_valid = true;
  s_hi.max_temp_c = 83.0;
  s_hi.system_cpu_pct = 50.0;
  const auto d_enter = eng.evaluate(s_hi);
  EXPECT_EQ(d_enter.state, rrg::GovernorState::kThermalThrottle);
  EXPECT_TRUE(d_enter.state_changed);
  EXPECT_EQ(d_enter.bg_cpu_max_pct, cfg.bg_cpu_max_throttle_pct);

  // Deadband (75C) holds THERMAL_THROTTLE without oscillation
  rrg::SystemSnapshot s_mid;
  s_mid.stamp_s = 12.0;
  s_mid.temp_valid = true;
  s_mid.max_temp_c = 75.0;
  s_mid.system_cpu_pct = 40.0;
  EXPECT_EQ(eng.evaluate(s_mid).state, rrg::GovernorState::kThermalThrottle);

  // Sustained <= 72C for 10s recovers to NORMAL
  rrg::SystemSnapshot s_lo1;
  s_lo1.stamp_s = 20.0;
  s_lo1.temp_valid = true;
  s_lo1.max_temp_c = 68.0;
  s_lo1.system_cpu_pct = 30.0;
  EXPECT_EQ(eng.evaluate(s_lo1).state, rrg::GovernorState::kThermalThrottle);

  rrg::SystemSnapshot s_lo2 = s_lo1;
  s_lo2.stamp_s = 30.5;
  const auto d_rec = eng.evaluate(s_lo2);
  EXPECT_EQ(d_rec.state, rrg::GovernorState::kNormal);
  EXPECT_TRUE(d_rec.state_changed);
}

TEST(PolicyEngineTest, DetectsRunawayThreadAndRssLeak)
{
  rrg::PolicyConfig cfg;
  cfg.runaway_thread_cpu_pct = 95.0;
  cfg.runaway_consecutive_ticks = 3;
  cfg.max_process_rss_mb = 256.0;
  rrg::PolicyEngine eng(cfg);

  for (int i = 1; i <= 3; ++i) {
    rrg::SystemSnapshot s;
    s.stamp_s = static_cast<double>(i);
    rrg::ProcessSample p;
    p.pid = 1001;
    p.comm = "scan_localizer";
    p.rss_mb = 300.0;
    rrg::ThreadSample th;
    th.pid = 1001;
    th.tid = 1002;
    th.proc_comm = "scan_localizer";
    th.thread_comm = "sloc_global";
    th.cpu_pct = 99.0;
    p.threads.push_back(th);
    s.processes.push_back(p);

    const auto d = eng.evaluate(s);
    if (i < 3) {
      EXPECT_EQ(d.anomalies.size(), 1u);  // RSS only
    } else {
      EXPECT_EQ(d.anomalies.size(), 2u);  // RSS + runaway thread
    }
  }
}

}  // namespace
