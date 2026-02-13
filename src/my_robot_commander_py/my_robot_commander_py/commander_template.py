#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from moveit.planning import MoveItPy
from moveit.planning import PlanningComponent
from moveit_configs_utils import MoveItConfigsBuilder
from moveit.core.robot_state import RobotState
from geometry_msgs.msg import PoseStamped
import tf_transformations

from example_interfaces.msg import Bool
from example_interfaces.msg import Float64MultiArray
from my_robot_interfaces.msg import PoseCommand


ROBOT_CONFIG = MoveItConfigsBuilder(robot_name="my_robot", package_name="my_robot_moveit_config")\
                                    .robot_description_semantic("config/my_robot.srdf", {"name": "my_robot"})\
                                    .to_dict()

ROBOT_CONFIG = { 
    **ROBOT_CONFIG,
    "planning_scene_monitor": {
            "name": "planning_scene_monitor",
            "robot_description": "robot_description",
            "joint_state_topic": "/joint_states",
            "attached_collision_object_topic": "/moveit_cpp/planning_scene_monitor",
            "publish_planning_scene_topic": "/moveit_cpp/publish_planning_scene",
            "monitored_planning_scene_topic": "/moveit_cpp/monitored_planning_scene",
            "wait_for_initial_state_timeout": 10.0,
        },
        "planning_pipelines": {
            "pipeline_names": ["ompl"]
        },
        "plan_request_params": {
            "planning_attempts": 1,
            "planning_pipeline": "ompl",
            "max_velocity_scaling_factor": 1.0,
            "max_acceleration_scaling_factor": 1.0
        },
        "ompl": {
            "planning_plugins": ["ompl_interface/OMPLPlanner"],
            "request_adapters": ["default_planning_request_adapters/ResolveConstraintFrames",
                            "default_planning_request_adapters/ValidateWorkspaceBounds",
                            "default_planning_request_adapters/CheckStartStateBounds",
                            "default_planning_request_adapters/CheckStartStateCollision"],
            "response_adapters": ["default_planning_response_adapters/AddTimeOptimalParameterization",
                             "default_planning_response_adapters/ValidateSolution",
                             "default_planning_response_adapters/DisplayMotionPath"],
            "start_state_max_bounds_error": 0.1
        }
}


class CommanderNode(Node):
    def __init__(self):
        super().__init__("Commander")
        self.robot_ = MoveItPy(node_name="moveit_py", config_dict=ROBOT_CONFIG)
        self.arm_ = self.robot_.get_planning_component("arm")
        self.gripper_ = self.robot_.get_planning_component("gripper")

        self.open_gripper_sub_ = self.create_subscription(Bool, "open_gripper", self.open_gripper_callback, 10)

        self.joint_cmd_sub_ = self.create_subscription(Float64MultiArray, "joint_command", self.joint_command_callback, 10)

        self.pose_cmd_sub_ = self.create_subscription(PoseCommand, "pose_command", self.pose_command_callback, 10)


    def go_to_named_target(self, name):
        self.arm_.set_start_state_to_current_state()
        self.arm_.set_goal_state(configuration_name= name)
        self.plan_and_execute(self.arm_)

    def go_to_joints_target(self, joints):
        if len(joints) != 6:
            return
        robot_state = RobotState(self.robot_.get_robot_model())
        joint_values = {
            "base_link_shoulder_link": joints[0],
            "shoulder_link_arm_link": joints[1],
            "arm_link_elbow_link": joints[2],
            "elbow_link_forearm_link": joints[3],
            "forearm_link_wrist_link": joints[4],
            "wrist_link_hand_link": joints[5]
        }
        robot_state.joint_positions = joint_values

        self.arm_.set_start_state_to_current_state()
        self.arm_.set_goal_state(robot_state=robot_state)
        self.plan_and_execute(self.arm_)

    def go_to_pose_target(self, x, y, z, roll, pitch, yaw):
        q_x, q_y, q_z, q_w = tf_transformations.quaternion_from_euler(roll, pitch, yaw)

        pose_goal = PoseStamped()
        pose_goal.header.frame_id = "base_link"
        pose_goal.pose.position.x = x
        pose_goal.pose.position.y = y
        pose_goal.pose.position.z = z
        pose_goal.pose.orientation.x = q_x
        pose_goal.pose.orientation.y = q_y
        pose_goal.pose.orientation.z = q_z
        pose_goal.pose.orientation.w = q_w

        self.arm_.set_start_state_to_current_state()
        self.arm_.set_goal_state(pose_stamped_msg=pose_goal, pose_link="tool_link")
        self.plan_and_execute(self.arm_)

    def open_gripper(self):
        self.gripper_.set_start_state_to_current_state()
        self.gripper_.set_goal_state(configuration_name="gripper_open")
        self.plan_and_execute(self.gripper_)

    def closed_gripper(self):
        self.gripper_.set_start_state_to_current_state()
        self.gripper_.set_goal_state(configuration_name="gripper_closed")
        self.plan_and_execute(self.gripper_)


    def plan_and_execute(self, interface):
        plan_result = interface.plan()
        if plan_result:
            self.robot_.execute(plan_result.trajectory, controllers=[])


    def open_gripper_callback(self, msg, Bool):
        if msg.data:
            self.open_gripper()
        else:
            self.closed_gripper()

    def joint_command_callback(self, msg, Float64MultiArray):
        self.go_to_joints_target(msg.data)


    def pose_command_callback(self, msg, PoseCommand):
        self.go_to_pose_target(msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw)


def main(args=None):
    rclpy.init(args=args)
    node = CommanderNode()
    rclpy.spin(node)
    rclpy.shutdown()