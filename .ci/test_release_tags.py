"""Exercise the actual workflow shell block without logging in or publishing images."""
import os
from pathlib import Path
import subprocess
import tempfile
import textwrap
import unittest


WORKFLOW = Path(__file__).resolve().parents[1] / '.github/workflows/main.workflow.yml'
STEP = WORKFLOW.read_text().split('      - name: Get Version\n', 1)[1]
SCRIPT = textwrap.dedent(STEP.split('        run: |\n', 1)[1].split('\n      - name:', 1)[0])
MATRIX = [('humble', '-humble'), ('humble', '-humble-arm64'), ('jazzy', '-jazzy'), ('jazzy', '-jazzy-arm64'),
          ('lyrical', '-lyrical'), ('lyrical', '-lyrical-arm64')]
V3_DISTROS = ('humble', 'jazzy')  # Released as *_v3 packages under the 3.x.y-old image tag base.


class ReleaseTagTest(unittest.TestCase):
    def version(self, tag, distro, suffix):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'github-output'
            script = SCRIPT.replace('${{ matrix.ros_distro }}', distro).replace('${{ matrix.tag_suffix }}', suffix)
            result = subprocess.run(['bash', '-eu', '-c', script], capture_output=True, text=True,
                                    env=dict(os.environ, GITHUB_REF='refs/tags/' + tag, GITHUB_OUTPUT=str(output)))
            return result, output.read_text() if output.exists() else ''

    def test_release_and_legacy_distro_tags(self):
        for tag, expected in [('v3.5.0', '3.5.0'), ('v3.5.0-old', '3.5.0'), ('v3.5.0-old-jazzy', '3.5.0'),
                              ('v3.5.0-humble', '3.5.0'), ('v3.5.0-kilted', '3.5.0'),
                              ('v3.5.0-lyrical', '3.5.0'), ('v3.5.0-jazzy', '3.5.0'),
                              ('v3.5.0-rc.1', '3.5.0-rc.1'), ('v3.1.1-jazzy.4', '3.1.1-jazzy.4')]:
            for distro, suffix in MATRIX:
                with self.subTest(tag=tag, suffix=suffix):
                    result, output = self.version(tag, distro, suffix)
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                    suffix_old = '-old' if distro in V3_DISTROS else ''
                    self.assertEqual(output, 'short_ref=' + expected + suffix_old + '\n')

    def test_invalid_tags_never_set_a_publish_version(self):
        for tag in ('v', 'v-kilted', 'v-lyrical', 'vlatest', 'v3.5.0+build', 'v3.5.0/branch'):
            for distro, suffix in MATRIX:
                with self.subTest(tag=tag, suffix=suffix):
                    result, output = self.version(tag, distro, suffix)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn('::error::', result.stdout)
                    self.assertEqual(output, '')

    def test_final_image_tag_length_boundary(self):
        for distro, suffix in MATRIX:
            for length in (128, 129):
                with self.subTest(suffix=suffix, length=length):
                    tag = 'v' + '1' * (length - len(suffix) - (len('-old') if distro in V3_DISTROS else 0))
                    result, output = self.version(tag, distro, suffix)
                    self.assertEqual(result.returncode == 0, length == 128)
                    self.assertEqual(bool(output), length == 128)


if __name__ == '__main__':
    unittest.main()
