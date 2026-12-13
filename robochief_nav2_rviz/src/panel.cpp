// Copyright 2026 TU Dortmund University
// SPDX-License-Identifier: Apache-2.0

// Nav2's own RViz panel (status, ETA, pause / reset, waypoints) plus a Dock button: the goal of
// robochief_nav2_bringup's dock.py, NavigateToPose to TF frame `dock` with config/docking.xml.
#include <cstdint>
#include <memory>
#include <string>

#include <QPushButton>  // NOLINT
#include <QTimer>  // NOLINT

#include "action_msgs/msg/goal_status_array.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_rviz_plugins/nav2_panel.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/frame_manager_iface.hpp"

namespace robochief_nav2_rviz
{
class Panel : public nav2_rviz_plugins::Nav2Panel
{
  using Navigate = nav2_msgs::action::NavigateToPose;
  using Status = action_msgs::msg::GoalStatusArray;

public:
  explicit Panel(QWidget * parent = nullptr)
  : Nav2Panel(parent), button_(new QPushButton("Dock"))
  {
    button_->setEnabled(false);
    layout()->addWidget(button_);
    connect(button_, &QPushButton::clicked, this, [this] {docking_ ? cancel() : dock();});
  }

  void onInitialize() override
  {
    Nav2Panel::onInitialize();
    node_ = getDisplayContext()->getRosNodeAbstraction().lock()->get_raw_node();
    client_ = rclcpp_action::create_client<Navigate>(node_, "navigate_to_pose");
    // RViz runs this node's callbacks in the GUI thread
    const auto watch = [this](const std::string & action, bool & active) {
        return node_->create_subscription<Status>(
          action + "/_action/status", rclcpp::QoS(1).reliable().transient_local(),
          [&active](const Status::SharedPtr msg) {
            active = false;
            for (const auto & g : msg->status_list) {
              active |= g.status >= action_msgs::msg::GoalStatus::STATUS_ACCEPTED &&
              g.status <= action_msgs::msg::GoalStatus::STATUS_CANCELING;
            }
          });
      };
    to_pose_sub_ = watch("navigate_to_pose", to_pose_);
    through_poses_sub_ = watch("navigate_through_poses", through_poses_);
    auto * timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this] {refresh();});
    timer->start(300);
  }

private:
  bool dock_pose(geometry_msgs::msg::PoseStamped & p)
  {
    Ogre::Vector3 t;
    Ogre::Quaternion q;
    if (!getDisplayContext()->getFrameManager()->getTransform(std::string("dock"), t, q)) {return false;}
    p.header.frame_id = getDisplayContext()->getFixedFrame().toStdString();
    p.pose.position.x = t.x;
    p.pose.position.y = t.y;
    p.pose.orientation.x = q.x;
    p.pose.orientation.y = q.y;
    p.pose.orientation.z = q.z;
    p.pose.orientation.w = q.w;
    return true;
  }

  void refresh()
  {
    const bool ready = client_->action_server_is_ready();
    if (!ready) {   // Nav2 is gone, and our goal with it
      docking_.reset();
      to_pose_ = through_poses_ = false;
    }
    geometry_msgs::msg::PoseStamped p;
    const bool dock = dock_pose(p), busy = to_pose_ || through_poses_;
    button_->setText(docking_ ? "Cancel Docking" : "Dock");
    button_->setEnabled(docking_ || (ready && dock && !busy));
    button_->setToolTip(
      docking_ ? "Stop the robot" : !ready ? "Nav2 is not running" : !dock ? "No TF frame 'dock'" :
      busy ? "The robot is driving: cancel that first" : "Drive to the dock and back into it");
  }

  void dock()
  {
    Navigate::Goal goal;
    if (!dock_pose(goal.pose)) {return;}
    // bt_navigator opens this path on ITS machine: RViz on another PC needs the same workspace path there
    goal.behavior_tree = ament_index_cpp::get_package_share_directory("robochief_nav2_bringup") + "/config/docking.xml";
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.goal_response_callback = [this](auto handle) {
        docking_ = handle;
        if (!handle) {RCLCPP_ERROR(node_->get_logger(), "Docking goal rejected");}
        refresh();
      };
    options.result_callback = [this](const auto & result) {
        if (docking_ && docking_->get_goal_id() == result.goal_id) {docking_.reset();}
        refresh();
      };
    client_->async_send_goal(goal, options);
    button_->setEnabled(false);
  }

  void cancel() {client_->async_cancel_goal(docking_);}

  QPushButton * button_;
  rclcpp::Node::SharedPtr node_;
  bool to_pose_{false}, through_poses_{false};   // a goal is being driven, whoever sent it
  rclcpp::Subscription<Status>::SharedPtr to_pose_sub_, through_poses_sub_;
  rclcpp_action::ClientGoalHandle<Navigate>::SharedPtr docking_;
  rclcpp_action::Client<Navigate>::SharedPtr client_;
};
}  // namespace robochief_nav2_rviz

PLUGINLIB_EXPORT_CLASS(robochief_nav2_rviz::Panel, rviz_common::Panel)
