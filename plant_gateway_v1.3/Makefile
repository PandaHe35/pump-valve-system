# ============================================================================
#  plant_gateway —— 海水泵阀系统边缘终端通讯网关
#
#  在目标机（RK3588 / aarch64）上直接编译：
#      make                 # 生成 build/plant_gateway
#      make release         # 去掉调试信息
#
#  在 x86 开发机上交叉编译：
#      make CROSS=aarch64-linux-gnu-
#
#  说明：CANM*（经典 CAN）与 CANFDM*（CAN-FD）符号都在 libpcie_mcdev.so 里，
#        libbsp_lib.so 提供板级初始化（bsp_init / probe_*）；两者目标机已预装于 /usr/lib。
# ============================================================================

TARGET   := plant_gateway
BUILD    := build

# 目标机原生 gcc，或交叉工具链前缀（如 aarch64-linux-gnu-）
CROSS    ?=
ifeq ($(strip $(CROSS)),)
CC       := gcc
else
CC       := $(CROSS)gcc
endif
STRIP    := $(CROSS)strip

# ---------------------------------------------------------------------------
#  目标机 glibc 启动文件残缺时的兜底（NOCTR=1）
#
#  部分 Buildroot 镜像在裁剪时把 /usr/lib/crt1.o 的符号表也 strip 掉了，
#  链接时会出现：
#      ld: error in crt1.o(.eh_frame); no .eh_frame_hdr table will be created
#      ld: warning: cannot find entry symbol _start; defaulting to 0x...
#  这样编出来的程序入口是"猜"的，main 返回后不会退出，而是跳回开头反复执行，
#  连一个 int main(void){return 0;} 都会挂住（实测 timeout 2s 被 kill）。
#
#  用  make NOCTR=1  启用工程自带的 src/start_aarch64.S，绕过 crt1.o。
#  代价：.init_array 里的构造函数不再自动执行（本工程不依赖，见 README §4.3）。
#  正常工具链不要加这个参数。
# ---------------------------------------------------------------------------
NOCTR    ?= 0

ifeq ($(strip $(NOCTR)),1)
  SFILES   := src/start_aarch64.S
  NOSTART  := -nostartfiles
  $(info 注意：NOCTR=1 —— 使用工程自带 _start，跳过 crt1.o/init_array)
else
  SFILES   :=
  NOSTART  :=
endif

CFILES   := $(wildcard src/*.c)
SRCS     := $(CFILES) $(SFILES)
OBJS     := $(patsubst src/%.c,$(BUILD)/%.o,$(CFILES)) \
            $(patsubst src/%.S,$(BUILD)/%.o,$(SFILES))
DEPS     := $(OBJS:.o=.d)

INC      := -Iinc

# -DSHM_CLIENT_MODE=1：共享内存由 BladeDaemon 创建，应用只 attach，退出时不销毁
BASE_CFLAGS := -std=gnu99 -O2 -g -Wall -Wextra -Wno-unused-parameter \
               -pthread $(INC) -DSHM_CLIENT_MODE=1 -D_GNU_SOURCE

# ---------------------------------------------------------------------------
# 链接库探测
#
# Buildroot 等精简镜像常常只装运行时库（librt.so.1 / libm.so.6），
# 不装开发用的符号链接（librt.so / libm.so），此时 -lrt / -lm 会让 ld 报
#   cannot find -lrt: No such file or directory
# 而 glibc 2.17 起 librt 已并入 libc，其实无需单独链接。
#
# 下面自动探测：能找到符号链接或 .a 才加 -lrt / -lm；
# 都找不到就跳过，并在构建时打印一行提示（不影响功能）。
# 手动强制：make RT_LIB=-lrt  或  make RT_LIB=
# ---------------------------------------------------------------------------
find_lib = $(firstword $(wildcard $(foreach d,$(LIB_DIRS),$(d)/lib$(1).so $(d)/lib$(1).a)))

LIB_DIRS  := /usr/lib /lib /usr/lib/aarch64-linux-gnu $(dir $(shell $(CC) -print-file-name=libc.so))

RT_LIB    ?= $(if $(call find_lib,rt),-lrt,)
MATH_LIB  ?= $(if $(call find_lib,m),-lm,)

LDFLAGS   := -pthread $(MATH_LIB) $(RT_LIB)
LDLIBS    := -lpcie_mcdev -lbsp_lib

.PHONY: all release clean install-tool check

all: $(BUILD)/$(TARGET)

$(BUILD)/$(TARGET): $(OBJS)
	@test -n "$(RT_LIB)"  || echo "注意：未找到 librt.so（Buildroot 精简镜像），跳过 -lrt；glibc 已包含该功能"
	@test -n "$(MATH_LIB)" || echo "注意：未找到 libm.so，跳过 -lm"
	$(CC) $(BASE_CFLAGS) $(OBJS) -o $@ $(NOSTART) $(LDFLAGS) $(LDLIBS)
	@echo "=== 构建完成: $@ ==="

$(BUILD)/%.o: src/%.c
	@mkdir -p $(BUILD)
	$(CC) $(BASE_CFLAGS) -MMD -MP -c $< -o $@

# 仅在 NOCTR=1 时参与编译（src/start_aarch64.S）
$(BUILD)/%.o: src/%.S
	@mkdir -p $(BUILD)
	$(CC) $(BASE_CFLAGS) -MMD -MP -c $< -o $@

release: BASE_CFLAGS += -DNDEBUG
release: all
	$(STRIP) --strip-debug $(BUILD)/$(TARGET)

# 随工程提供只读总线监视工具，便于现场点表核对（不发送任何帧）
install-tool: check
	$(CC) $(BASE_CFLAGS) tools/can_monitor.c -o $(BUILD)/can_monitor $(LDFLAGS) $(LDLIBS)

check:
	@echo "CC         = $(CC)"
	@echo "SRCS       = $(SRCS)"
	@echo "LDFLAGS    = $(LDFLAGS)"
	@echo "LDLIBS     = $(LDLIBS)"
	@echo "librt 探测 = $(if $(RT_LIB),找到 $(call find_lib,rt),未找到，跳过 -lrt)"
	@echo "libm  探测 = $(if $(MATH_LIB),找到 $(call find_lib,m),未找到，跳过 -lm)"

clean:
	rm -rf $(BUILD)

-include $(DEPS)
