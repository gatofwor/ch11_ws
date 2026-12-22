#include <algorithm>
#include <chrono>
#include <exception>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/planning_scene_components.hpp>
#include <moveit_msgs/srv/get_planning_scene.hpp>

using moveit::planning_interface::MoveGroupInterface;

void check_scene(const rclcpp::Node::SharedPtr& node, bool require_board)
{
  using GetPlanningScene = moveit_msgs::srv::GetPlanningScene;
  using namespace std::chrono_literals;
  auto client = node->create_client<GetPlanningScene>("/get_planning_scene");
  if (!client->wait_for_service(8s))
    throw std::runtime_error("Planning-scene service unavailable");
  for (int attempt = 0; attempt < 3; ++attempt)
  {
    auto request = std::make_shared<GetPlanningScene::Request>();
    request->components.components = moveit_msgs::msg::PlanningSceneComponents::WORLD_OBJECT_NAMES;
    auto response = client->async_send_request(request);
    if (response.wait_for(3s) != std::future_status::ready)
    {
      client->remove_pending_request(response.request_id);
      RCLCPP_WARN(node->get_logger(), "Planning-scene reply timed out. Retrying.");
      continue;
    }
    const auto reply = response.get();
    const auto& objects = reply->scene.world.collision_objects;
    const auto present = [&objects](const std::string& id) {
      return std::any_of(objects.begin(), objects.end(), [&id](const auto& object) { return object.id == id; });
    };
    if (present("table") && (!require_board || present("board")))
      return;
    throw std::runtime_error("Required collision geometry missing. Check scene.py.");
  }
  throw std::runtime_error("Planning scene did not reply");
}

void run(const rclcpp::Node::SharedPtr& node)
{
  const auto target = node->get_parameter("target").as_string();
  const bool execute = node->get_parameter("execute").as_bool();
  const bool require_board = node->get_parameter("require_board").as_bool();
  MoveGroupInterface arm(node, "arm", nullptr, rclcpp::Duration::from_seconds(20));
  if (!arm.getCurrentState(10.0))
    throw std::runtime_error("No current state. Check /clock and /joint_states.");

  check_scene(node, require_board);

  arm.setPoseReferenceFrame("world");
  arm.setPlanningTime(5.0);
  arm.setNumPlanningAttempts(5);
  arm.setMaxVelocityScalingFactor(0.3);
  arm.setMaxAccelerationScalingFactor(0.3);
  arm.setGoalPositionTolerance(0.005);
  arm.setStartStateToCurrentState();

  // The position is the FK of 'ready', rounded to micrometres.
  const bool valid = target == "xyz" ?
      arm.setPositionTarget(0.392178, 0.0, 0.446350, "ee_link") :
      arm.setNamedTarget(target);
  if (!valid)
    throw std::runtime_error("Unknown or invalid target: " + target);

  MoveGroupInterface::Plan plan;
  if (arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    throw std::runtime_error("Planning failed. No execution requested.");
  RCLCPP_INFO(node->get_logger(), "Planned %zu points for %s",
              plan.trajectory_.joint_trajectory.points.size(), target.c_str());
  if (!execute)
  {
    RCLCPP_INFO(node->get_logger(), "Plan only. Robot remains at its start state.");
    return;
  }
  if (arm.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
    throw std::runtime_error("Execution failed. Inspect the controller result.");
  RCLCPP_INFO(node->get_logger(), "Execution succeeded");
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto options = rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("arm_demo", options);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread worker([&executor]() { executor.spin(); });
  int status = 0;
  try
  {
    run(node);
  }
  catch (const std::exception& error)
  {
    RCLCPP_ERROR(node->get_logger(), "%s", error.what());
    status = 1;
  }
  executor.cancel();
  worker.join();
  rclcpp::shutdown();
  return status;
}
