Import("env")
import os

def merge_bin(source, target, env):
    firmware = str(target[0])
    board = env.BoardConfig()
    mcu = board.get("build.mcu", "esp32")
    flash_mode = env.GetProjectOption("board_build.flash_mode", "dio")
    flash_freq = board.get("build.f_flash", "40000000L").replace("L", "")
    flash_freq_m = str(int(int(flash_freq) / 1000000)) + "m"
    flash_size = board.get("upload.flash_size", "4MB")

    esptool_package = None
    for package_name in ("tool-esptool", "tool-esptoolpy"):
        try:
            esptool_package = env.PioPlatform().get_package_dir(package_name)
        except KeyError:
            continue
        if esptool_package:
            break
    if not esptool_package:
        raise RuntimeError("PlatformIO esptool package is not installed")

    esptool = next(
        (os.path.join(esptool_package, name)
         for name in ("esptool.exe", "esptool", "esptool.py")
         if os.path.isfile(os.path.join(esptool_package, name))),
        None,
    )
    if not esptool:
        raise RuntimeError("PlatformIO esptool entry point is missing")
    output = os.path.join(env.subst("$BUILD_DIR"), "firmware_merged.bin")

    extra = env.get("FLASH_EXTRA_IMAGES", [])
    print("=== FLASH_EXTRA_IMAGES ===")
    for offset, path in extra:
        print(f"  {offset} -> {env.subst(path)}")
    print(f"  APP -> 0x10000 {firmware}")
    print("==========================")

    cmd = (["$PYTHONEXE", esptool] if esptool.endswith(".py") else [esptool]) + [
        "--chip", mcu,
        "merge_bin",
        "--flash_mode", flash_mode,
        "--flash_freq", flash_freq_m,
        "--flash_size", flash_size,
        "-o", output,
    ]

    for offset, path in extra:
        cmd.extend([offset, env.subst(path)])

    cmd.extend(["0x10000", firmware])

    return env.Execute(env.VerboseAction(" ".join(cmd), "Merging firmware into single binary"))

env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", merge_bin)
