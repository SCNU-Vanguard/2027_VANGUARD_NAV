#!/usr/bin/env python3
"""Launch installed RViz with explicit sampler bindings on Mesa drivers.

Copy only rendering resources to a temporary ament overlay. System ROS files
remain untouched; the overlay disappears when RViz exits.
"""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    resource = Path(get_package_share_directory('rviz_rendering')) / 'ogre_media'
    executable = Path(get_package_prefix('rviz2')) / 'lib/rviz2/rviz2'
    with tempfile.TemporaryDirectory(prefix='rmuc2027_rviz_') as temporary:
        prefix = Path(temporary)
        index = prefix / 'share/ament_index/resource_index/packages'
        index.mkdir(parents=True)
        (index / 'rviz_rendering').touch()
        target = prefix / 'share/rviz_rendering/ogre_media'
        shutil.copytree(resource, target)
        shader = target / 'materials/glsl120/indexed_8bit_image.frag'
        source = shader.read_text()
        source = source.replace('#version 120', '#version 120\n#extension GL_ARB_shading_language_420pack : require')
        source = source.replace('uniform sampler2D eight_bit_image;', 'layout(binding = 0) uniform sampler2D eight_bit_image;')
        source = source.replace('uniform sampler1D palette;', 'layout(binding = 1) uniform sampler1D palette;')
        shader.write_text(source)
        environment = dict(os.environ)
        environment['AMENT_PREFIX_PATH'] = temporary + os.pathsep + environment.get('AMENT_PREFIX_PATH', '')
        process = subprocess.Popen([str(executable), *sys.argv[1:]], env=environment)
        def stop_child(signum, _frame):
            if process.poll() is None:
                process.send_signal(signum)
        signal.signal(signal.SIGTERM, stop_child)
        try:
            return process.wait()
        except KeyboardInterrupt:
            # Launch signals the entire process group, including the child.
            return process.wait()


if __name__ == '__main__':
    sys.exit(main())
