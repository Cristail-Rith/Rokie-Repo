#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Run the Kibo-RPC mission by visiting each checkpoint in the mission data."""

import json
import math
import threading

import actionlib
import rospy
from geometry_msgs.msg import PoseStamped
from platform_msgs.msg import UserLogic
from platform_msgs.srv import StopProcessingUserNode, StopProcessingUserNodeResponse
from krpc_ib2_msgs.msg import CheckpointPassedAction, CheckpointPassedGoal
from krpc_ib2_msgs.srv import CheckPoints, MissionFinished, MissionStart
from ib2_msgs.msg import CtlCommandAction, CtlCommandGoal, CtlCommandResult, CtlStatusType


class UserTemplate:
    """ROS node that starts, performs, and reports the mission flow."""

    SERVER_TIMEOUT = 30.0
    ACTION_TIMEOUT = 180.0

    def __init__(self):
        rospy.init_node('krpc_user')

        self._command = actionlib.SimpleActionClient('/ctl/command', CtlCommandAction)
        self._checkpoint_client = actionlib.SimpleActionClient(
            '/event/checkpoint_passed', CheckpointPassedAction)

        self._mission_start = rospy.ServiceProxy('/event/mission_start', MissionStart)
        self._mission_finished = rospy.ServiceProxy('/event/mission_finished', MissionFinished)
        self._checkpoints = rospy.ServiceProxy('/mission/get_checkpoints', CheckPoints)

        self._start_subscriber = rospy.Subscriber(
            '/ib2_user/start', UserLogic, self._callback_start)  # DO NOT REMOVE THIS LINE
        self._stop_server = rospy.Service(
            '/ib2_user/stop', StopProcessingUserNode, self._stop_processing)  # DO NOT REMOVE THIS LINE

        self._state_lock = threading.Lock()
        self._started = False
        self._action_active = False
        rospy.set_param('/ib2_user/ready', True)  # DO NOT REMOVE THIS LINE

    @staticmethod
    def _wait_for_server(name, wait_function):
        if not wait_function(rospy.Duration(UserTemplate.SERVER_TIMEOUT)):
            rospy.logerr('Timed out waiting for %s', name)
            return False
        return True

    def _notify_mission_start(self):
        rospy.wait_for_service('/event/mission_start', timeout=self.SERVER_TIMEOUT)
        response = self._mission_start()
        rospy.loginfo('mission_start: success=%s message=%s', response.success, response.message)
        return response.success

    def _notify_mission_finished(self):
        rospy.wait_for_service('/event/mission_finished', timeout=self.SERVER_TIMEOUT)
        response = self._mission_finished()
        rospy.loginfo('mission_finished: success=%s message=%s', response.success, response.message)
        return response.success

    @staticmethod
    def _number_list(value, expected_length, field_name):
        if not isinstance(value, list) or len(value) < expected_length:
            raise ValueError('%s must contain at least %d numbers' % (field_name, expected_length))
        numbers = [float(item) for item in value[:expected_length]]
        if not all(math.isfinite(item) for item in numbers):
            raise ValueError('%s contains a non-finite number' % field_name)
        return numbers

    def _parse_checkpoint(self, checkpoint):
        checkpoint_id = checkpoint.get(
            'checkpoint_id', checkpoint.get('checkpointid', checkpoint.get('id')))
        if checkpoint_id is None:
            raise ValueError('checkpoint is missing checkpoint_id')

        position = self._number_list(checkpoint.get('position'), 3, 'position')
        attitude = checkpoint.get('attitude') or {}
        if not isinstance(attitude, dict):
            raise ValueError('attitude must be an object')
        quaternion = attitude.get('quaternion')
        if quaternion is None:
            quaternion = checkpoint.get('quaternion')
        # A missing target attitude means keep the default identity orientation.
        if quaternion is None:
            quaternion = [0.0, 0.0, 0.0, 1.0]
        quaternion = self._number_list(quaternion, 4, 'attitude.quaternion')

        return {
            'checkpoint_id': int(checkpoint_id),
            'position': position,
            'quaternion': quaternion,
        }

    def _get_checkpoint_targets(self):
        rospy.wait_for_service('/mission/get_checkpoints', timeout=self.SERVER_TIMEOUT)
        response = self._checkpoints()
        rospy.loginfo('get_checkpoints: success=%s message=%s', response.success, response.message)
        if not response.success:
            raise RuntimeError('checkpoint service failed: %s' % response.message)

        payload = json.loads(response.message)
        raw_checkpoints = payload.get('checkpoints', payload.get('Checkpoints'))
        if not isinstance(raw_checkpoints, list) or not raw_checkpoints:
            raise ValueError('checkpoint response contains no checkpoints')

        targets = [self._parse_checkpoint(item) for item in raw_checkpoints
                   if isinstance(item, dict)]
        if not targets:
            raise ValueError('checkpoint response contains no valid checkpoint objects')

        targets.sort(key=lambda target: target['checkpoint_id'])
        ids = [target['checkpoint_id'] for target in targets]
        if len(ids) != len(set(ids)):
            raise ValueError('checkpoint response contains duplicate checkpoint IDs')
        rospy.loginfo('Mission route contains %d checkpoints: %s', len(targets), ids)
        return targets

    def _move_to_checkpoint(self, checkpoint):
        if not self._wait_for_server('/ctl/command', self._command.wait_for_server):
            return False

        position = checkpoint['position']
        quaternion = checkpoint['quaternion']
        target = PoseStamped()
        target.header.frame_id = 'iss_body'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = position
        (target.pose.orientation.x, target.pose.orientation.y,
         target.pose.orientation.z, target.pose.orientation.w) = quaternion

        goal = CtlCommandGoal()
        goal.target = target
        goal.type = CtlStatusType(type=CtlStatusType.MOVE_TO_ABSOLUTE_TARGET)

        rospy.loginfo('Moving to checkpoint %d at (%.3f, %.3f, %.3f)',
                      checkpoint['checkpoint_id'], *position)
        with self._state_lock:
            self._action_active = True
        try:
            self._command.send_goal(goal)
            if not self._command.wait_for_result(rospy.Duration(self.ACTION_TIMEOUT)):
                rospy.logerr('Movement to checkpoint %d timed out', checkpoint['checkpoint_id'])
                self._command.cancel_goal()
                return False
            result = self._command.get_result()
            success = result is not None and result.type == CtlCommandResult.TERMINATE_SUCCESS
            rospy.loginfo('Movement result for checkpoint %d: %s',
                          checkpoint['checkpoint_id'], result)
            return success
        finally:
            with self._state_lock:
                self._action_active = False

    def _notify_checkpoint_passed(self, checkpoint_id):
        if not self._wait_for_server('/event/checkpoint_passed', self._checkpoint_client.wait_for_server):
            return False
        goal = CheckpointPassedGoal(checkpoint_id=checkpoint_id)
        self._checkpoint_client.send_goal(goal)
        if not self._checkpoint_client.wait_for_result(rospy.Duration(self.ACTION_TIMEOUT)):
            rospy.logerr('Checkpoint evaluation timed out for checkpoint %d', checkpoint_id)
            self._checkpoint_client.cancel_goal()
            return False
        result = self._checkpoint_client.get_result()
        if result is None:
            rospy.logerr('Checkpoint %d returned no result', checkpoint_id)
            return False
        rospy.loginfo('Checkpoint %d evaluation: success=%s message=%s',
                      checkpoint_id, result.success, result.message)
        return result.success

    def _run_mission(self):
        if not self._notify_mission_start():
            raise RuntimeError('mission start was rejected')

        checkpoints = self._get_checkpoint_targets()
        for checkpoint in checkpoints:
            if rospy.is_shutdown():
                return False
            checkpoint_id = checkpoint['checkpoint_id']
            if not self._move_to_checkpoint(checkpoint):
                raise RuntimeError('could not move to checkpoint %d' % checkpoint_id)
            # The simulator evaluates position, camera centering, and attitude here.
            if not self._notify_checkpoint_passed(checkpoint_id):
                raise RuntimeError('checkpoint %d did not pass evaluation' % checkpoint_id)

        if rospy.is_shutdown():
            return False
        return self._notify_mission_finished()

    def _callback_start(self, msg):
        with self._state_lock:
            if self._started:
                rospy.logwarn('Start request already handled')
                return
            self._started = True

        rospy.loginfo('Starting mission: %s', msg)
        try:
            if not self._run_mission():
                rospy.logerr('Mission did not finish successfully')
        except Exception as exc:
            rospy.logerr('Mission stopped: %s', exc)

    def _stop_processing(self, request):
        try:
            with self._state_lock:
                action_active = self._action_active
            if action_active:
                self._command.cancel_goal()
            if self._checkpoint_client.get_state() in (0, 1, 6, 7):
                self._checkpoint_client.cancel_goal()
            rospy.loginfo('Stopped user mission processing')
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.SUCCESS)
        except Exception as exc:
            rospy.logerr('Could not stop mission processing: %s', exc)
            return StopProcessingUserNodeResponse(
                result=StopProcessingUserNodeResponse.ERROR)

    def run(self):
        rospy.spin()


if __name__ == '__main__':
    UserTemplate().run()
