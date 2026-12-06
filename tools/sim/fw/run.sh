#!/bin/sh
# run one firmware program inside the robot root: /opt/beni/run.sh md_function_v2 [args]
exec chroot /opt/beni/root /bin/sh -c ". /etc/profile.d/environment.sh 2>/dev/null; cd /md/bin; exec \"\$@\"" sh "$@"
