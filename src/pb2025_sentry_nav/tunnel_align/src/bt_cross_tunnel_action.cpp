// Copyright 2026 PFA Navigation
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

#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_behavior_tree/bt_action_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tunnel_align/action/cross_tunnel.hpp"

namespace tunnel_align
{

class CrossTunnelBtAction
  : public nav2_behavior_tree::BtActionNode<tunnel_align::action::CrossTunnel>
{
public:
  CrossTunnelBtAction(
    const std::string & xml_tag_name, const std::string & action_name,
    const BT::NodeConfiguration & conf)
  : BtActionNode<tunnel_align::action::CrossTunnel>(xml_tag_name, action_name, conf)
  {
  }

  void on_tick() override
  {
    nav_msgs::msg::Path path;
    if (getInput("path", path)) {
      goal_.path = path;
    } else {
      goal_.path = nav_msgs::msg::Path();
    }

    double expected_heading = 0.0;
    const bool has_heading = static_cast<bool>(getInput("expected_heading", expected_heading));
    bool use_expected = true;
    getInput("use_expected_heading", use_expected);
    goal_.expected_heading_rad = static_cast<float>(expected_heading);
    goal_.use_expected_heading = has_heading && use_expected;
  }

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {
        BT::InputPort<nav_msgs::msg::Path>("path", "Global Nav2 path through the tunnel"),
        BT::InputPort<double>(
          "expected_heading", 0.0, "Seed tunnel axis heading (rad in odom frame)"),
        BT::InputPort<bool>(
          "use_expected_heading", true, "Whether to seed alignment with expected_heading"),
      });
  }
};

}  // namespace tunnel_align

BT_REGISTER_NODES(factory)
{
  BT::NodeBuilder builder =
    [](const std::string & name, const BT::NodeConfiguration & config) {
      return std::make_unique<tunnel_align::CrossTunnelBtAction>(name, "cross_tunnel", config);
    };
  factory.registerBuilder<tunnel_align::CrossTunnelBtAction>("CrossTunnel", builder);
}
