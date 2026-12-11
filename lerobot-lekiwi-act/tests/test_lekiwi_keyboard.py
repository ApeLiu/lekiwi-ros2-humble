import unittest

from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig


class KeyboardDirectionTests(unittest.TestCase):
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
