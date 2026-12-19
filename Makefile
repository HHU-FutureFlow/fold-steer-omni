# 两块板各自管理源文件和固件，根目录只负责编译，不自动烧录。
.PHONY: all chassis gimbal clean
all: chassis gimbal

chassis gimbal:
	$(MAKE) -C $@ all

clean:
	$(MAKE) -C chassis clean
	$(MAKE) -C gimbal clean
