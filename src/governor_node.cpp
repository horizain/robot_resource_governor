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

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot_resource_governor/core_api.hpp"

namespace rrg
{

class GovernorNode : public rclcpp::Node {
public:
  GovernorNode()
  : Node("robot_resource_governor")
  {
    GovernorConfig cfg;
    cfg.cgroup_root = declare_parameter<std::string>("cgroup_root", cfg.cgroup_root);
    cfg.dry_run = declare_parameter<bool>("dry_run", cfg.dry_run);
    cfg.interval_ms = declare_parameter<int>("interval_ms", cfg.interval_ms);
    cfg.policy.cpu_high_pct =
      declare_parameter<double>("cpu_high_pct", cfg.policy.cpu_high_pct);
    cfg.policy.cpu_low_pct =
      declare_parameter<double>("cpu_low_pct", cfg.policy.cpu_low_pct);
    cfg.policy.temp_high_c =
      declare_parameter<double>("temp_high_c", cfg.policy.temp_high_c);
    cfg.policy.temp_low_c =
      declare_parameter<double>("temp_low_c", cfg.policy.temp_low_c);
    cfg.policy.max_process_rss_mb =
      declare_parameter<double>("max_process_rss_mb", cfg.policy.max_process_rss_mb);

    shed_enable_ = declare_parameter<bool>("shed_enable", false);
    shed_target_node_ = declare_parameter<std::string>(
      "shed_target_node", "scan_localizer");
    shed_subsample_normal_ = declare_parameter<int>("shed_subsample_normal", 2);
    shed_subsample_throttle_ = declare_parameter<int>("shed_subsample_throttle", 3);
    shed_subsample_overload_ = declare_parameter<int>("shed_subsample_overload", 4);
    shed_global_time_normal_ms_ = declare_parameter<double>(
      "shed_global_time_normal_ms", 250.0);
    shed_global_time_overload_ms_ = declare_parameter<double>(
      "shed_global_time_overload_ms", 120.0);

    gov_ = std::make_unique<ResourceGovernor>(cfg);
    if (shed_enable_ && !shed_target_node_.empty()) {
      param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
        this, shed_target_node_);
      gov_->set_shed_callback(
        [this](int shed_level, GovernorState state) {
          onShedTransition(shed_level, state);
        });
    }

    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10);

    const auto period = std::chrono::milliseconds(
      cfg.interval_ms > 100 ? cfg.interval_ms : 1000);
    timer_ = create_wall_timer(period, [this]() {onTimer();});

    const auto & topo = gov_->topology();
    RCLCPP_INFO(
      get_logger(),
      "robot_resource_governor started (cores=%s hetero=%d big=%s little=%s shed=%d)",
      CpuTopology::format_cpuset(topo.all_online).c_str(),
      topo.heterogeneous ? 1 : 0,
      CpuTopology::format_cpuset(topo.big_cores).c_str(),
      CpuTopology::format_cpuset(topo.little_cores).c_str(),
      shed_enable_ ? 1 : 0);
  }

private:
  void onShedTransition(int shed_level, GovernorState state)
  {
    if (!param_client_ || !param_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "shed target '%s' parameter service not ready (shed_level=%d)",
        shed_target_node_.c_str(), shed_level);
      return;
    }
    int target_sub = shed_subsample_normal_;
    double target_global_ms = shed_global_time_normal_ms_;
    if (shed_level == 1) {
      target_sub = shed_subsample_throttle_;
    } else if (shed_level >= 2) {
      target_sub = shed_subsample_overload_;
      target_global_ms = shed_global_time_overload_ms_;
    }
    std::vector<rclcpp::Parameter> updates;
    updates.emplace_back("scan_subsample", target_sub);
    updates.emplace_back("global_max_time_ms", target_global_ms);
    (void)param_client_->set_parameters(updates);
    RCLCPP_INFO(
      get_logger(),
      "applied shedding level %d (%s) to '%s': scan_subsample=%d global_max_time_ms=%.1f",
      shed_level, governor_state_name(state), shed_target_node_.c_str(),
      target_sub, target_global_ms);
  }

  void onTimer()
  {
    const auto t_now = now();
    const auto st = gov_->tick(t_now.seconds());

    using diagnostic_msgs::msg::DiagnosticStatus;
    diagnostic_msgs::msg::DiagnosticArray da;
    da.header.stamp = t_now;

    DiagnosticStatus ds;
    ds.name = "robot_resource_governor";
    ds.hardware_id = "host_cpu";
    if (!st.anomalies.empty() || st.state == GovernorState::kOverloadShedding) {
      ds.level = DiagnosticStatus::ERROR;
    } else if (st.state == GovernorState::kThermalThrottle) {
      ds.level = DiagnosticStatus::WARN;
    } else {
      ds.level = DiagnosticStatus::OK;
    }
    ds.message = governor_state_name(st.state);

    auto add_kv = [&ds](const std::string & k, const std::string & v) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = k;
        kv.value = v;
        ds.values.push_back(kv);
      };
    add_kv("system_cpu_pct", std::to_string(st.system_cpu_pct));
    add_kv("max_temp_c", st.temp_valid ? std::to_string(st.max_temp_c) : "n/a");
    add_kv("bg_cpu_max_pct", std::to_string(st.bg_cpu_max_pct));
    add_kv("shed_level", std::to_string(st.shed_level));
    add_kv("shed_enable", shed_enable_ ? "1" : "0");
    add_kv("shed_target_node", shed_target_node_);
    add_kv("cgroup_active", st.cgroup_active ? "1" : "0");
    add_kv("managed_threads", std::to_string(st.managed_threads));
    add_kv("anomaly_count", std::to_string(st.anomalies.size()));

    da.status.push_back(ds);
    diag_pub_->publish(da);
  }

  bool shed_enable_{false};
  std::string shed_target_node_{"scan_localizer"};
  int shed_subsample_normal_{2};
  int shed_subsample_throttle_{3};
  int shed_subsample_overload_{4};
  double shed_global_time_normal_ms_{250.0};
  double shed_global_time_overload_ms_{120.0};

  std::unique_ptr<ResourceGovernor> gov_;
  std::shared_ptr<rclcpp::AsyncParametersClient> param_client_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rrg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rrg::GovernorNode>());
  rclcpp::shutdown();
  return 0;
}
