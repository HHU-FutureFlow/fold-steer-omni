"""Compile the real video receiver and command task against local hardware stubs."""
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory
import os

root = Path(__file__).resolve().parents[1]
with TemporaryDirectory() as folder:
    tmp = Path(folder)
    for name in ("main usart ins_task master_process bsp_usart daemon bsp_log "
                 "message_center general_def dji_motor bmi088 bsp_dwt folding can_comm").split():
        (tmp / (name + ".h")).touch()
    exe = tmp / "video.exe"
    run([os.environ.get("HOST_CC", "gcc"), "-std=c11", "-DREMOTE_SRC_VIDEO_LINK=1",
         "-I"+folder, "-Igimbal/application", "-Igimbal/modules/remote",
         "-Igimbal/modules/master_machine", "tests/video_link_test.c", "-lm", "-o", exe],
        cwd=root, check=True)
    run([exe], check=True)
