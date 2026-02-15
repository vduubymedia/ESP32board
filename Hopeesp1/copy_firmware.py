Import("env")
import os, shutil

def after_build(source, target, env):
    build_dir = env.subst("$BUILD_DIR")
    src = os.path.join(build_dir, "firmware.bin")
    dst = os.path.join(env.subst("$PROJECT_DIR"), "firmware.bin")
    if os.path.exists(src):
        shutil.copy(src, dst)
        print("Copied firmware.bin ->", dst)
    else:
        print("firmware.bin not found at", src)

env.AddPostAction("buildprog", after_build)
