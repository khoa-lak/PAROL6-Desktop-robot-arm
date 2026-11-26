Import("env")
import os
import shutil

def generate_bin_and_hex(source, target, env):
    elf_path = str(target[0])
    build_dir = os.path.dirname(elf_path)
    bin_path = os.path.join(build_dir, "firmware.bin")
    hex_path = os.path.join(build_dir, "firmware.hex")

    objcopy = env.subst("$OBJCOPY")
    env.Execute(f'"{objcopy}" -O binary "{elf_path}" "{bin_path}"')
    env.Execute(f'"{objcopy}" -O ihex "{elf_path}" "{hex_path}"')

    out_dir = os.path.join(env.subst("$PROJECT_DIR"), "build_output")
    os.makedirs(out_dir, exist_ok=True)
    prefix = "TEST_USB_F103VET6" if env.subst("$PIOENV") == "test_usb" else "PAROL6_STM32F103VET6"
    shutil.copy2(bin_path, os.path.join(out_dir, f"{prefix}.bin"))
    shutil.copy2(hex_path, os.path.join(out_dir, f"{prefix}.hex"))
    print(f"[BUILD_OUTPUT] Exported .bin and .hex to: {out_dir}")

env.AddPostAction("$BUILD_DIR/${PROGNAME}.elf", generate_bin_and_hex)
