"""手振りの launch が、camera:= の値ごとに正しいカメラと画像トピックを選ぶこと。何も起動しない。"""

import importlib.util
from pathlib import Path
import unittest

from launch import LaunchContext


spec = importlib.util.spec_from_file_location(
    'wave_launch', Path(__file__).resolve().parents[1] / 'launch' / 'wave_webcam.launch.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def context(**values):
    result = LaunchContext()
    defaults = {'camera': 'webcam', 'image_topic': '', 'width': 'auto', 'fps': '30'}
    result.launch_configurations.update({**defaults, **values})
    return result


class WaveLaunchTest(unittest.TestCase):
    def test_each_camera_starts_only_its_own_node(self):
        for camera in ('webcam', 'realsense', 'external'):
            started = [name for name in ('webcam', 'realsense')
                       if module.camera_is(name).evaluate(context(camera=camera))]
            self.assertEqual(started, [] if camera == 'external' else [camera])

    def test_image_topic_follows_camera(self):
        self.assertEqual(module.image_topic().perform(context(camera='webcam')), module.WEBCAM_IMAGE)
        self.assertEqual(module.image_topic().perform(context(camera='realsense')), module.REALSENSE_IMAGE)
        self.assertEqual(module.image_topic().perform(context(camera='external')), module.REALSENSE_IMAGE)

    def test_given_image_topic_wins(self):
        for camera in ('external', 'realsense'):
            self.assertEqual(
                module.image_topic().perform(context(camera=camera, image_topic='/other/image')), '/other/image')

    def test_auto_width_keeps_one_frame_under_half_a_megabyte(self):
        for camera, expected in (('webcam', '320'), ('realsense', '424')):
            width = module.width().perform(context(camera=camera))
            self.assertEqual(width, expected)
            self.assertLess(int(width) * 240 * 3, 500_000)
        self.assertEqual(module.width().perform(context(camera='realsense', width='640')), '640')

    def test_fps_is_float_for_webcam_and_int_for_realsense(self):
        self.assertEqual(module.fps('float').perform(context(fps='15')), '15.0')
        self.assertEqual(module.fps('int').perform(context(fps='15')), '15')


if __name__ == '__main__':
    unittest.main()
