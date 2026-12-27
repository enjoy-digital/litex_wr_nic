# Makefile for kernel module
KERNEL_VERSION:=$(shell uname -r)
KERNEL_PATH?=/lib/modules/$(KERNEL_VERSION)/build
ARCH?=$(shell uname -m)

ccflags-y := -DDEBUG

# Module name: another one for each gateware when a host has several boards (make DRIVER_NAME=...).
DRIVER_NAME ?= litepcie

obj-m = $(DRIVER_NAME).o liteuart.o
$(DRIVER_NAME)-objs = main.o
#liteuart-objs = liteuart.o


all: $(DRIVER_NAME).ko liteuart.ko

$(DRIVER_NAME).ko: main.c
	make -C $(KERNEL_PATH) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) M=$(shell pwd) modules

$(DRIVER_NAME).ko: litepcie.h config.h flags.h csr.h soc.h

liteuart.ko: liteuart.c
	make -C $(KERNEL_PATH) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) M=$(shell pwd) modules

clean:
	make -C $(KERNEL_PATH) ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) M=$(shell pwd) clean
	rm -f *~
