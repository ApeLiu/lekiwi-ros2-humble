import json
import unittest
from unittest.mock import patch

from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
from lerobot.utils.errors import DeviceNotConnectedError
from lerobot.robots.lekiwi.freshness import stamp as source_stamp


class KeyboardDirectionTests(unittest.TestCase):
    def test_only_complete_valid_new_feedback_refreshes_its_timestamp(self):
        robot = LeKiwiClient(LeKiwiClientConfig(remote_ip="127.0.0.1", cameras={}))
        self.assertEqual(robot.last_observation_at, float("-inf"))
        valid = dict.fromkeys(robot._state_order, 0.0) | {"_cams": [], "_lekiwi": source_stamp()}
        with patch.object(robot, "_poll_and_get_latest_message", return_value=[json.dumps(valid).encode()]):
            _, state = robot._get_data()
        self.assertTrue(robot.last_observation_at > 0)
        stamp = robot.last_observation_at
        for malformed in ({"_cams": [], "_lekiwi": source_stamp()}, valid | {"arm_shoulder_pan.pos": float("nan")},
                          valid | {"arm_gripper.pos": 150.0}):
            with patch.object(robot, "_poll_and_get_latest_message", return_value=[json.dumps(malformed).encode()]):
                _, cached = robot._get_data()
            self.assertEqual(robot.last_observation_at, stamp)
            self.assertIs(cached, state)
        with patch.object(robot, "_poll_and_get_latest_message", return_value=None):
            robot._get_data()
        self.assertEqual(robot.last_observation_at, stamp)

    def test_malformed_initial_multipart_headers_never_become_valid_feedback(self):
        robot = LeKiwiClient(LeKiwiClientConfig(remote_ip="127.0.0.1", cameras={}))
        for frames in ([], [b"null"], [b"[]"], [b'"string"'], [b'{"_cams": null}'],
                       [b'{"_cams": "front"}', b"jpeg"],
                       [b'{"_cams": ["front", "front"]}', b"a", b"b"],
                       [b'{"_cams": ["front"]}']):
            with self.subTest(frames=frames), patch.object(robot, "_poll_and_get_latest_message", return_value=frames):
                with self.assertRaises(DeviceNotConnectedError):
                    robot._get_data()
                self.assertEqual(robot.last_observation_at, float("-inf"))

    def test_speed_keys_do_not_conflict_with_recording_and_change_once_per_press(self):
        robot = LeKiwiClient(LeKiwiClientConfig(remote_ip="127.0.0.1", cameras={}))
        for _ in range(10):
            robot._from_keyboard_to_base_action({"r"})
        self.assertEqual(robot.speed_index, 0)
        for _ in range(10):
            robot._from_keyboard_to_base_action({"+"})
        self.assertEqual(robot.speed_index, 1)
        robot._from_keyboard_to_base_action(set())
        robot._from_keyboard_to_base_action({"+"})
        self.assertEqual(robot.speed_index, 2)
        for _ in range(10):
            robot._from_keyboard_to_base_action({"-"})
        self.assertEqual(robot.speed_index, 1)

    def test_inverting_keyboard_strafe_changes_only_y(self):
        standard = LeKiwiClient(LeKiwiClientConfig(remote_ip="127.0.0.1", cameras={}))
        reversed_strafe = LeKiwiClient(LeKiwiClientConfig(
            remote_ip="127.0.0.1", cameras={}, keyboard_invert_strafe=True,
        ))
        for keys in ("a", "d", "w", "s", "z", "x", "wa", "dx", "ad", ""):
            with self.subTest(keys=keys):
                original = standard._from_keyboard_to_base_action(set(keys))
                actual = reversed_strafe._from_keyboard_to_base_action(set(keys))
                self.assertEqual(actual, original | {"y.vel": -original["y.vel"]})
