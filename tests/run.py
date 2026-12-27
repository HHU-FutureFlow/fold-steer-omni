"""在本机编译并运行测试，不修改实际标定参数，也不访问硬件。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from subprocess import run
import os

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
    test("-Ishared", "-I"+g, "tests/fold_test.c", g+"/folding.c")
