# Makefile of the LiteX NIC driver (litex_nic.ko)
KERNEL_VERSION:=$(shell uname -r)
KERNEL_PATH?=/lib/modules/$(KERNEL_VERSION)/build
ARCH?=$(shell uname -m)

ccflags-y := -DDEBUG

# One driver runs on all the boards at all the link speeds: it reads the registers and the options of a
# board when it starts. To only support some of them (Mb/s for the speeds), names as in the kernel log:
#   make BOARDS="sqrl_acorn" SPEEDS="1000"
BOARDS ?=
SPEEDS ?=

empty :=
space := $(empty) $(empty)
comma := ,
ifneq ($(strip $(BOARDS)),)
ccflags-y += -DLITEX_NIC_BOARDS='$(subst $(space),$(comma),$(patsubst %,"%",$(strip $(BOARDS))))'
endif
ifneq ($(strip $(SPEEDS)),)
ccflags-y += -DLITEX_NIC_SPEEDS='$(subst $(space),$(comma),$(strip $(SPEEDS)))'
endif

obj-m = litex_nic.o liteuart.o
litex_nic-objs = main.o

# Always, for both modules: the kernel's build knows what changed (BOARDS and SPEEDS too).
.PHONY: all clean
all:
	make -C $(KERNEL_PATH) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) M=$(shell pwd) modules

clean:
	make -C $(KERNEL_PATH) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) M=$(shell pwd) clean
	rm -f *~
