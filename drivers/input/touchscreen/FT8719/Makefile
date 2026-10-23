# Makefile for the focaltech touchscreen drivers.


obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_core.o
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_ex_fun.o
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_ex_mode.o
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_gesture.o
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_esdcheck.o
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_point_report_check.o
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_proximity.o

obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_flash_spi.o

# the FT8719 speaks the v1 SPI protocol, not the v2 of focaltech_spi_v2.c
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_spi.o

obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_debug.o
obj-$(CONFIG_TOUCHSCREEN_FT8719)	+=  focaltech_hp.o
