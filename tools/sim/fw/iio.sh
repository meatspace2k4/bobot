#!/bin/sh
# the two BMI270s as the kernel's IIO interface shows them: device0 on spi6 (head camera), device1 on spi0 (body)
R=/opt/beni/root
mkdir -p $R/sys/bus/iio/devices
i=0
for spi in spi6 spi0; do
  d=$R/sys/hw/platform/soc/$spi/spi_master/$spi/$spi.0/iio:device$i
  mkdir -p $d/buffer $d/scan_elements $d/trigger
  echo bmi270 > $d/name
  echo 0 > $d/buffer/enable; echo 2 > $d/buffer/length
  echo 800 > $d/in_accel_sampling_frequency; echo 800 > $d/in_anglvel_sampling_frequency
  for a in in_accel_x in_accel_y in_accel_z in_anglvel_x in_anglvel_y in_anglvel_z in_temp in_timestamp; do echo 0 > $d/scan_elements/${a}_en; done
  echo > $d/trigger/current_trigger
  ln -sfn ../../../hw/platform/soc/$spi/spi_master/$spi/$spi.0/iio:device$i $R/sys/bus/iio/devices/iio:device$i
  t=$R/sys/hw/platform/soc/$spi/spi_master/$spi/$spi.0/trigger$i
  mkdir -p $t; echo bmi270-dev$i > $t/name
  ln -sfn ../../../hw/platform/soc/$spi/spi_master/$spi/$spi.0/trigger$i $R/sys/bus/iio/devices/trigger$i
  rm -f "$R/dev/iio:device$i"; mkfifo "$R/dev/iio:device$i"
  i=$((i+1))
done
