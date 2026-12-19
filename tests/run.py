"""在本机编译并运行测试，不修改实际标定参数，也不访问硬件。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from subprocess import run
import os
import re

os.chdir(Path(__file__).resolve().parents[1])
cc = os.environ.get("HOST_CC","gcc")
c = "chassis/application/chassis"
g = "gimbal/application/gimbal"
with TemporaryDirectory() as tmp:
    exe = str(Path(tmp)/"test.exe")
    def test(*args):
        run([cc,"-std=c11","-Wall","-Wextra",*args,"-lm","-o",exe], check=True)
        run([exe],check=True)
    test("-I"+c,"tests/steering_test.c",c+"/steering.c",c+"/swerve_power.c")
    for board in ("chassis", "gimbal"):
        referee = board + "/modules/referee"
        test("-Ishared", "-I"+referee, "tests/referee_test.c", referee+"/crc_ref.c")
    header = "fold_calibration.h"
    original = (Path("shared")/header).read_text(encoding="utf8")
    for flag in (0, 1):
        case = re.sub(r"(?m)^#define FOLD_YAW_VALID .*",f"#define FOLD_YAW_VALID {flag}",original)
        case = re.sub(r"(?m)^#define FOLD_YAW_RAD .*","#define FOLD_YAW_RAD "+("0.25f" if flag else "NAN"),case)
        (Path(tmp)/header).write_text(case,encoding="utf8")
        test("-I"+tmp,"-I"+g,"tests/fold_test.c",g+"/folding.c")
