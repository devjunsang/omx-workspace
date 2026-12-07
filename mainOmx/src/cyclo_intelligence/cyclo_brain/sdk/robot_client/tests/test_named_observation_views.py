"""Selected named state views preserve reception identity and command isolation."""

from types import SimpleNamespace
from unittest import mock

import numpy as np
import pytest

import test_initial_pose_sync as sync_tests
from test_initial_pose_sync import RobotClient, robot_client_impl
from test_observation_capture import specification, ReceptionHistory, InputAssembler


@pytest.fixture
def client():
    with mock.patch.object(RobotClient, "_init_subscriptions"):
        bot = RobotClient("ffw_sg2_rev1", defer_subscriptions=True)
    bot._config = {"cameras": {}, "sensors": {}, "joint_groups": {
        "body": {"role": "follower", "msg_type": "sensor_msgs/msg/JointState", "topic": "/state",
                 "joint_names": ["a", "b", "unused"]}}}
    bot.configure_joint_views({"selected": {"parent": "body", "joint_names": ["b", "a"]}})
    bot._joint_children = {"body": ["selected"]}
    yield bot
    bot.close()


def feed(client, names, positions, stamp):
    with mock.patch.object(robot_client_impl.time, "monotonic", return_value=stamp):
        client._update_joint("body", SimpleNamespace(name=names, position=positions, velocity=[], effort=[]))


def test_named_view_order_missing_unused_joints_and_history(client):
    spec = specification("joint:selected", (-1., 0.))
    history = ReceptionHistory(spec)
    client.attach_observation_capture(history)
    feed(client, ["a", "b"], [1., 2.], 10.)
    feed(client, ["b", "a"], [4., 3.], 11.)
    values = InputAssembler(spec, {"stack": np.stack}).assemble(history, anchor_s=11.)
    np.testing.assert_array_equal(values["input"], [[2., 1.], [4., 3.]])
    with mock.patch.object(robot_client_impl.time, "monotonic", return_value=11.1):
        snapshot = client.get_required_input_snapshot({"joint:selected"}, max_age_s=.2)
    np.testing.assert_array_equal(snapshot["joint_positions"]["selected"], [4., 3.])
    assert snapshot["reception_monotonic_timestamps"]["joint:selected"] == 11.
    with mock.patch.object(robot_client_impl.time, "monotonic", return_value=12.):
        with pytest.raises(ValueError, match="stale"):
            client.get_required_input_snapshot({"joint:selected"}, max_age_s=.2)


@pytest.mark.parametrize("names,values", [(["a"], [1.]), (["a", "b"], [1.]),
                                         (["a", "b", "a"], [1., 2., 3.]),
                                         (["a", "b"], [1., float("nan")]), ([], [])])
def test_bad_named_message_invalidates_latest_view(client, names, values):
    feed(client, ["a", "b"], [1., 2.], 10.)
    feed(client, names, values, 11.)
    with pytest.raises(ValueError, match="Missing input"):
        client.get_required_input_snapshot({"joint:selected"})
    assert client._input_received_monotonic["joint:selected"] == 10.


def test_only_selected_groups_receive_prediction_hold_and_slow_start():
    helper = sync_tests.InitialPoseSyncCommandTest()
    bot = helper._make_client("ffw_sg2_rev1")
    helper._seed_joint_state(bot)
    keys = ["arm_left", "arm_right"]
    values = np.arange(16, dtype=np.float64)
    np.testing.assert_array_equal(bot.publish_action_with_receipt(values, keys), values)
    bot.publish_current_pose_hold(keys)
    bot.publish_initial_pose_sync(values, keys)
    for key in bot._action_groups:
        assert len(bot._command_publishers[f"leader_{key}"].messages) == (3 if key in keys else 0)


def test_dual_preview_qualifies_both_arms_without_robot_commands():
    bot = RobotClient("omx_dual", defer_subscriptions=True)
    assert sorted(bot._action_groups) == ["left", "right"]
    assert not bot._command_publishers
    prediction = np.arange(12, dtype=np.float64)
    names, values = bot.build_action_preview(prediction, ["left", "right"])
    assert names[:2] == ["left.joint1", "left.joint2"]
    assert names[6:8] == ["right.joint1", "right.joint2"]
    np.testing.assert_array_equal(values, prediction)
    assert bot.build_action_preview(prediction[:-1], ["left", "right"])[0] == []
    assert bot.build_action_preview(prediction[:6], ["left"])[0] == []


def _dual_command_client():
    bot = RobotClient("omx_dual", defer_subscriptions=True)
    for key, cfg in bot._action_groups.items():
        bot._command_publishers[f"leader_{key}"] = sync_tests.FakePublisher()
        bot._command_joint_names[f"leader_{key}"] = list(cfg["joint_names"])
    return bot


def _feed_arm(bot, side, positions):
    names = ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper_joint_1"]
    bot._update_joint_groups((f"follower_{side}",),
                             SimpleNamespace(name=names, position=positions, velocity=[], effort=[]))


def test_dual_real_commands_split_by_arm_with_controller_joint_names():
    bot = _dual_command_client()
    assert bot._action_groups["left"]["topic"] == "/omx/left/follower/arm_controller/joint_trajectory"
    assert bot._action_groups["right"]["topic"] == "/omx/right/follower/arm_controller/joint_trajectory"
    action = np.arange(12, dtype=np.float64)
    np.testing.assert_array_equal(bot.publish_action_with_receipt(action, ["left", "right"]), action)
    for side, expected in (("left", action[:6]), ("right", action[6:])):
        msg = bot._command_publishers[f"leader_{side}"].messages[-1]
        assert list(msg["joint_names"])[0] == "joint1"
        np.testing.assert_array_equal(msg["points"][0].positions, expected)
    with pytest.raises(ValueError):
        bot.publish_action_with_receipt(action[:6], ["left", "right"])


def test_dual_hold_uses_each_arms_own_state():
    bot = _dual_command_client()
    _feed_arm(bot, "left", [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    _feed_arm(bot, "right", [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6])
    assert "joint1" not in bot._joint_positions_by_name
    bot.publish_current_pose_hold(["left", "right"])
    left = bot._command_publishers["leader_left"].messages[-1]["points"][0].positions
    right = bot._command_publishers["leader_right"].messages[-1]["points"][0].positions
    np.testing.assert_allclose(left, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    np.testing.assert_allclose(right, [-0.1, -0.2, -0.3, -0.4, -0.5, -0.6])


def test_dual_hold_refuses_when_one_arm_state_is_missing():
    bot = _dual_command_client()
    _feed_arm(bot, "left", [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    with pytest.raises(RuntimeError, match="right.joint1"):
        bot.publish_current_pose_hold(["left", "right"])