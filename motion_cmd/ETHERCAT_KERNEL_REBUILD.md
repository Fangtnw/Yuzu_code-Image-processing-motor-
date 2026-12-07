# EtherCAT master missing after a kernel update

## Observed on 2026-12-07

`sudo /etc/init.d/ethercat start` failed with:

```text
modprobe: FATAL: Module ec_master not found in directory /lib/modules/6.8.0-149-generic
```

The running kernel was `6.8.0-149-generic` (`uname -r`). The EtherCAT modules
`ec_master.ko` and `ec_generic.ko` were present only under
`/lib/modules/6.8.0-124-generic` and `/lib/modules/6.8.0-138-generic`.
`modinfo` showed the `-138` module had `6.8.0-138-generic` vermagic, so it
cannot be reused for `-149`. The EtherCAT source tree's `Makefile` was still
configured with `LINUX_SOURCE_DIR=/usr/src/linux-headers-6.8.0-138-generic`.

The kernel changed because `/usr/bin/unattended-upgrade` installed Ubuntu HWE
kernel `6.8.0-149-generic` and its headers on **2026-11-30 06:53**. This is
recorded in `/var/log/apt/history.log` and `/var/log/dpkg.log`. A later boot
selected the new kernel. This was an automatic system package update, not a
change made by the ROS motor code or by adding Motor 7. The exact reboot time
was not established.

## Rebuild for the running kernel

Keep ROS motor control stopped while repairing the master. The `-149` headers
were present on this machine. Build from the existing IgH source tree using
its previous configure options, changing only the kernel-header path:

```bash
cd ~/kyutech/ethercat
./configure --prefix=/opt/etherlab --sysconfdir=/etc \
  --with-linux-dir=/usr/src/linux-headers-$(uname -r) --enable-generic
make -j"$(nproc)" modules
sudo make modules_install
sudo depmod -a
sudo /etc/init.d/ethercat start
```

Verify before launching the motor controller:

```bash
uname -r
modinfo ec_master | grep -E 'filename|vermagic'
modinfo ec_generic | grep -E 'filename|vermagic'
/opt/etherlab/bin/ethercat slaves -v
```

Both module `vermagic` values should match the running kernel. The master
should start, then all connected slaves should appear. The module build and
restart steps above were **documented but not executed by Codex**; their
success and the three-controller slave order still require live verification.

For later kernel updates, repeat the build against the new `uname -r` before
using the machine. Do not copy modules from an older kernel directory.
