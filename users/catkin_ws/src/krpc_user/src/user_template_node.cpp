#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <platform_msgs/UserLogic.h>
#include <platform_msgs/StopProcessingUserNode.h>
#include <geometry_msgs/PoseStamped.h>
#include <ib2_msgs/CtlCommandAction.h>
#include <ib2_msgs/CtlCommandGoal.h>
#include <ib2_msgs/CtlCommandResult.h>
#include <ib2_msgs/CtlStatusType.h>
#include <krpc_ib2_msgs/CheckPoints.h>
#include <krpc_ib2_msgs/MissionFinished.h>
#include <krpc_ib2_msgs/MissionStart.h>
#include <krpc_ib2_msgs/CheckpointPassedAction.h>
#include <krpc_ib2_msgs/CheckpointPassedGoal.h>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <algorithm>
#include <cmath>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
const double kServerTimeout = 30.0;
const double kActionTimeout = 180.0;

struct CheckpointTarget {
    int id;
    geometry_msgs::PoseStamped pose;
};

std::vector<double> readArray(const boost::property_tree::ptree& parent,
                              const std::string& key, std::size_t length) {
    const boost::property_tree::ptree& values = parent.get_child(key);
    std::vector<double> result;
    for (boost::property_tree::ptree::const_iterator it = values.begin();
         it != values.end() && result.size() < length; ++it) {
        const double value = it->second.get_value<double>();
        if (!std::isfinite(value)) {
            throw std::runtime_error(key + " contains a non-finite number");
        }
        result.push_back(value);
    }
    if (result.size() != length) {
        throw std::runtime_error(key + " has too few values");
    }
    return result;
}
}  // namespace

class UserTemplate {
public:
    explicit UserTemplate(ros::NodeHandle& nh)
        : nh_(nh),
          command_client_("/ctl/command", true),
          checkpoint_client_("/event/checkpoint_passed", true),
          action_active_(false),
          started_(false) {
        start_sub_ = nh_.subscribe("/ib2_user/start", 1,
                                   &UserTemplate::startCallback, this);  // DO NOT REMOVE THIS LINE
        stop_service_ = nh_.advertiseService("/ib2_user/stop",
                                              &UserTemplate::stopProcessing, this);  // DO NOT REMOVE THIS LINE

        mission_start_ = nh_.serviceClient<krpc_ib2_msgs::MissionStart>("/event/mission_start");
        mission_finished_ = nh_.serviceClient<krpc_ib2_msgs::MissionFinished>("/event/mission_finished");
        checkpoints_ = nh_.serviceClient<krpc_ib2_msgs::CheckPoints>("/mission/get_checkpoints");
        ros::param::set("/ib2_user/ready", true);  // DO NOT REMOVE THIS LINE
    }

    void run() {
        ros::AsyncSpinner spinner(2);
        spinner.start();
        ros::waitForShutdown();
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber start_sub_;
    ros::ServiceServer stop_service_;
    actionlib::SimpleActionClient<ib2_msgs::CtlCommandAction> command_client_;
    actionlib::SimpleActionClient<krpc_ib2_msgs::CheckpointPassedAction> checkpoint_client_;
    ros::ServiceClient mission_start_;
    ros::ServiceClient mission_finished_;
    ros::ServiceClient checkpoints_;
    std::mutex state_mutex_;
    bool action_active_;
    bool started_;

    bool notifyMissionStart() {
        if (!mission_start_.waitForExistence(ros::Duration(kServerTimeout))) {
            ROS_ERROR("Timed out waiting for /event/mission_start");
            return false;
        }
        krpc_ib2_msgs::MissionStart service;
        if (!mission_start_.call(service)) {
            ROS_ERROR("Could not call /event/mission_start");
            return false;
        }
        ROS_INFO("mission_start: success=%s message=%s",
                 service.response.success ? "true" : "false", service.response.message.c_str());
        return service.response.success;
    }

    bool notifyMissionFinished() {
        if (!mission_finished_.waitForExistence(ros::Duration(kServerTimeout))) {
            ROS_ERROR("Timed out waiting for /event/mission_finished");
            return false;
        }
        krpc_ib2_msgs::MissionFinished service;
        if (!mission_finished_.call(service)) {
            ROS_ERROR("Could not call /event/mission_finished");
            return false;
        }
        ROS_INFO("mission_finished: success=%s message=%s",
                 service.response.success ? "true" : "false", service.response.message.c_str());
        return service.response.success;
    }

    bool getCheckpointTargets(std::vector<CheckpointTarget>& targets) {
        if (!checkpoints_.waitForExistence(ros::Duration(kServerTimeout))) {
            ROS_ERROR("Timed out waiting for /mission/get_checkpoints");
            return false;
        }
        krpc_ib2_msgs::CheckPoints service;
        if (!checkpoints_.call(service) || !service.response.success) {
            ROS_ERROR("Could not get checkpoints: %s", service.response.message.c_str());
            return false;
        }

        try {
            std::istringstream json(service.response.message);
            boost::property_tree::ptree root;
            boost::property_tree::read_json(json, root);
            const boost::property_tree::ptree& items = root.get_child("checkpoints");
            for (boost::property_tree::ptree::const_iterator item = items.begin();
                 item != items.end(); ++item) {
                const boost::property_tree::ptree& checkpoint = item->second;
                CheckpointTarget target;
                target.id = checkpoint.get<int>("checkpoint_id",
                             checkpoint.get<int>("checkpointid", checkpoint.get<int>("id", -1)));
                if (target.id < 0) throw std::runtime_error("checkpoint has no valid ID");

                const std::vector<double> position = readArray(checkpoint, "position", 3);
                target.pose.header.frame_id = "iss_body";
                target.pose.pose.position.x = position[0];
                target.pose.pose.position.y = position[1];
                target.pose.pose.position.z = position[2];

                std::vector<double> quaternion(4, 0.0);
                quaternion[3] = 1.0;
                const boost::optional<const boost::property_tree::ptree&> attitude =
                    checkpoint.get_child_optional("attitude");
                if (attitude && attitude->get_child_optional("quaternion")) {
                    quaternion = readArray(*attitude, "quaternion", 4);
                } else if (checkpoint.get_child_optional("quaternion")) {
                    quaternion = readArray(checkpoint, "quaternion", 4);
                }
                target.pose.pose.orientation.x = quaternion[0];
                target.pose.pose.orientation.y = quaternion[1];
                target.pose.pose.orientation.z = quaternion[2];
                target.pose.pose.orientation.w = quaternion[3];
                targets.push_back(target);
            }
        } catch (const std::exception& error) {
            ROS_ERROR("Invalid checkpoint response: %s", error.what());
            targets.clear();
            return false;
        }

        if (targets.empty()) {
            ROS_ERROR("Checkpoint response contains no checkpoints");
            return false;
        }
        std::sort(targets.begin(), targets.end(),
                  [](const CheckpointTarget& left, const CheckpointTarget& right) {
                      return left.id < right.id;
                  });
        std::set<int> ids;
        for (std::vector<CheckpointTarget>::const_iterator item = targets.begin();
             item != targets.end(); ++item) {
            if (!ids.insert(item->id).second) {
                ROS_ERROR("Checkpoint response contains duplicate ID %d", item->id);
                targets.clear();
                return false;
            }
        }
        ROS_INFO("Loaded %lu checkpoints", static_cast<unsigned long>(targets.size()));
        return true;
    }

    bool moveToCheckpoint(const CheckpointTarget& checkpoint) {
        if (!command_client_.waitForServer(ros::Duration(kServerTimeout))) {
            ROS_ERROR("Timed out waiting for /ctl/command");
            return false;
        }
        ib2_msgs::CtlCommandGoal goal;
        goal.target = checkpoint.pose;
        goal.type.type = ib2_msgs::CtlStatusType::MOVE_TO_ABSOLUTE_TARGET;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            action_active_ = true;
        }
        command_client_.sendGoal(goal);
        const bool finished = command_client_.waitForResult(ros::Duration(kActionTimeout));
        if (!finished) {
            ROS_ERROR("Movement to checkpoint %d timed out", checkpoint.id);
            command_client_.cancelGoal();
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                action_active_ = false;
            }
            return false;
        }
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            action_active_ = false;
        }
        const ib2_msgs::CtlCommandResultConstPtr result = command_client_.getResult();
        return result && result->type == ib2_msgs::CtlCommandResult::TERMINATE_SUCCESS;
    }

    bool notifyCheckpointPassed(int checkpoint_id) {
        if (!checkpoint_client_.waitForServer(ros::Duration(kServerTimeout))) {
            ROS_ERROR("Timed out waiting for /event/checkpoint_passed");
            return false;
        }
        krpc_ib2_msgs::CheckpointPassedGoal goal;
        goal.checkpoint_id = checkpoint_id;
        checkpoint_client_.sendGoal(goal);
        if (!checkpoint_client_.waitForResult(ros::Duration(kActionTimeout))) {
            ROS_ERROR("Checkpoint evaluation timed out for ID %d", checkpoint_id);
            checkpoint_client_.cancelGoal();
            return false;
        }
        const krpc_ib2_msgs::CheckpointPassedResultConstPtr result = checkpoint_client_.getResult();
        if (!result) return false;
        ROS_INFO("Checkpoint %d evaluation: success=%s message=%s",
                 checkpoint_id, result->success ? "true" : "false", result->message.c_str());
        return result->success;
    }

    void startCallback(const platform_msgs::UserLogic::ConstPtr& msg) {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (started_) {
                ROS_WARN("Start request already handled");
                return;
            }
            started_ = true;
        }
        ROS_INFO_STREAM("Starting mission: " << *msg);

        if (!notifyMissionStart()) return;
        std::vector<CheckpointTarget> targets;
        if (!getCheckpointTargets(targets)) return;
        for (std::vector<CheckpointTarget>::const_iterator target = targets.begin();
             target != targets.end() && ros::ok(); ++target) {
            ROS_INFO("Processing checkpoint %d", target->id);
            if (!moveToCheckpoint(*target)) {
                ROS_ERROR("Failed to move to checkpoint %d", target->id);
                return;
            }
            // The simulator checks position, camera centering, and attitude.
            if (!notifyCheckpointPassed(target->id)) {
                ROS_ERROR("Checkpoint %d failed evaluation", target->id);
                return;
            }
        }
        if (ros::ok() && !notifyMissionFinished()) {
            ROS_ERROR("Mission finish notification failed");
        }
    }

    bool stopProcessing(platform_msgs::StopProcessingUserNode::Request& request,
                        platform_msgs::StopProcessingUserNode::Response& response) {
        (void)request;
        bool action_active = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            action_active = action_active_;
        }
        if (action_active) command_client_.cancelGoal();
        if (checkpoint_client_.getState() == actionlib::SimpleClientGoalState::ACTIVE ||
            checkpoint_client_.getState() == actionlib::SimpleClientGoalState::PENDING) {
            checkpoint_client_.cancelGoal();
        }
        ROS_INFO("Stopped user mission processing");
        response.result = platform_msgs::StopProcessingUserNodeResponse::SUCCESS;
        return true;
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "krpc_user_cpp");
    ros::NodeHandle nh("~");
    UserTemplate user(nh);
    user.run();
    return 0;
}
