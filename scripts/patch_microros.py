# Patches micro_ros_platformio after PlatformIO installs it.
# Needed so libmicroros cross-build gets clock_gettime() on Linux hosts.

Import("env")

import glob
import os
import re

PATCH_MARKER = "microros_clock_stub.h"
CLOCK_BLOCK = """
    clock_stub = "{}/include/microros_clock_stub.h".format(env['PROJECT_DIR'])
    clock_include_flag = ""
    if os.path.exists(clock_stub):
        safe_stub = os.path.expanduser("~/.microros_build/microros_clock_stub.h")
        os.makedirs(os.path.dirname(safe_stub), exist_ok=True)
        shutil.copy2(clock_stub, safe_stub)
        clock_include_flag = " -include{}".format(safe_stub)

    cmake_toolchain = library_builder.CMakeToolchain(
"""

OLD_CMAKE = """    cmake_toolchain = library_builder.CMakeToolchain(
"""

OLD_CFLAGS = """        "{} {} -DCLOCK_MONOTONIC=0 -D'__attribute__(x)='".format(' '.join(env['CFLAGS']), ' '.join(env['CCFLAGS'])),
        "{} {} -fno-rtti -DCLOCK_MONOTONIC=0 -D'__attribute__(x)='".format(' '.join(env['CXXFLAGS']), ' '.join(env['CCFLAGS']))
"""

NEW_CFLAGS = """        "{} {} -DCLOCK_MONOTONIC=0 -D'__attribute__(x)='{}".format(' '.join(env['CFLAGS']), ' '.join(env['CCFLAGS']), clock_include_flag),
        "{} {} -fno-rtti -DCLOCK_MONOTONIC=0 -D'__attribute__(x)='{}".format(' '.join(env['CXXFLAGS']), ' '.join(env['CCFLAGS']), clock_include_flag)
"""


def patch_extra_script(path: str) -> bool:
    with open(path, "r", encoding="utf-8") as handle:
        text = handle.read()
    if PATCH_MARKER in text:
        return False
    if OLD_CMAKE not in text or OLD_CFLAGS not in text:
        print("patch_microros: unexpected extra_script.py format at", path)
        return False
    text = text.replace(OLD_CMAKE, CLOCK_BLOCK, 1)
    text = text.replace(OLD_CFLAGS, NEW_CFLAGS, 1)
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(text)
    print("patch_microros: patched", path)
    return True


lib_root = os.path.join(env["PROJECT_LIBDEPS_DIR"], env["PIOENV"])
for script_path in glob.glob(os.path.join(lib_root, "micro_ros_platformio", "extra_script.py")):
    patch_extra_script(script_path)
