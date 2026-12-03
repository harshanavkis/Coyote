obj-m := ptdma_q.o
# amy, rose, clara run NixOS kernel 7.2.6; build inside Coyote/shell.nix (see ../README.md)
KDIR ?= /nix/store/a6bzjg7xjlsp8z0nwjkbmq0q22nvnlqq-linux-7.2.6-dev/lib/modules/7.2.6/build

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
