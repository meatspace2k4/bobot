#!/bin/sh
# mounts for the robot root at /opt/beni/root (run once after the VM boots)
R=/opt/beni/root
mountpoint -q $R/proc || mount -t proc proc $R/proc
# /dev: the firmware's own, in memory and bounded. No block devices: its programs run as root and md_sys manages
# storage, so the VM's disks are not there to be found.
if mountpoint -q $R/dev && [ -e $R/dev/vda ]; then umount -l $R/dev/shm 2>/dev/null; umount -l $R/dev; fi
if ! mountpoint -q $R/dev; then
  mount -t tmpfs -o size=256m,mode=755 tmpfs $R/dev
  mknod -m 666 $R/dev/null c 1 3; mknod -m 666 $R/dev/zero c 1 5
  mknod -m 666 $R/dev/random c 1 8; mknod -m 666 $R/dev/urandom c 1 9; mknod -m 666 $R/dev/tty c 5 0
  mkdir $R/dev/shm
fi
mountpoint -q $R/dev/shm || mount -t tmpfs -o size=1g tmpfs $R/dev/shm
mountpoint -q $R/tmp || mount -t tmpfs -o size=256m tmpfs $R/tmp
mountpoint -q $R/run || mount -t tmpfs -o size=64m tmpfs $R/run
# /sys: the VM's own cpu tree, plus the board id the robot's kernel gives (0x3001, this robot, from its package)
if ! mountpoint -q $R/sys; then
  mount -t tmpfs tmpfs $R/sys
  mkdir -p $R/sys/devices $R/sys/class/socinfo
  mount --bind /sys/devices $R/sys/devices
  echo 0x3001 > $R/sys/class/socinfo/board_id
fi
# the chip's log devices: main is a pipe that fwlink.py reads (the programs each keep their own place in a plain
# file and write over each other); the others are not read and go nowhere
[ -p $R/dev/log_main ] || { rm -f $R/dev/log_main; mkfifo $R/dev/log_main; }
chmod 666 $R/dev/log_main
for l in radio events system; do ln -sf /dev/null $R/dev/log_$l; done
# the secure world: the sim has none, so the robot root's libteec is the stand-in built from teec.c
# (it answers the activation question as an activated robot; the robot's own library stays beside it)
if [ /opt/beni/teec.c -nt $R/usr/lib/libteec.sim.so ] || [ ! -e $R/usr/lib/libteec.sim.so ]; then
  gcc -shared -fPIC -O1 -nostdlib -Wl,-soname,libteec.so.1 -o $R/usr/lib/libteec.sim.so /opt/beni/teec.c
fi
ln -sfn libteec.sim.so $R/usr/lib/libteec.so.1
