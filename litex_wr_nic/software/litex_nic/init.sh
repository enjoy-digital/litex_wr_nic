#!/bin/sh
# TODO: use udev instead

# Check if litex_nic module is already installed.
FOUND=$(lsmod | grep litex_nic)
if [ "$FOUND" != "" ] ; then
    echo "litex_nic module already installed."
    exit 0
fi

# Automatically remove liteuart module if installed.
FOUND=$(lsmod | grep liteuart)
if [ "$FOUND" != "" ] ; then
    rmmod liteuart.ko
fi

# Boards and speeds of the last build, if it was restricted: kept when the module is built again below.
if [ -f litex_nic.ko ] ; then
    [ -n "$BOARDS" ] || BOARDS=$(modinfo -F boards litex_nic.ko | tr -d '()"' | tr ',' ' ')
    [ -n "$SPEEDS" ] || SPEEDS=$(modinfo -F speeds litex_nic.ko | tr -d '()"' | tr ',' ' ')
    export BOARDS SPEEDS
fi

# Install litex_nic module.
INS=$(insmod litex_nic.ko 2>&1)
if [ "$?" != "0" ] ; then
    ERR=$(echo $INS | sed -s "s/.*litex_nic.ko: //")
    case $ERR in
    'Invalid module format')
        set -e
        echo "Kernel may have changed, try to rebuild module"
        make -s clean
        make -s
        insmod litex_nic.ko
        set +e
        ;;
    'No such file or directory')
        set -e
        echo "Module not compiled"
        make -s
        insmod litex_nic.ko
        set +e
        ;;
    'Required key not available')
        echo "Can't insert kernel module, secure boot is probably enabled"
        echo "Please disable it from BIOS"
        exit 1
        ;;
    *)
        >&2 echo $INS
        exit 1
    esac
fi

# Install liteuart module.
insmod liteuart.ko

# Stop time synchronization services if they exist and are running to prevent interfering with PCIe
# PTM and phc2sys.
for service in chrony systemd-timesyncd; do
    if systemctl is-active --quiet "$service"; then
        echo "Stopping $service to ensure PCIe PTM and phc2sys can operate correctly..."
        systemctl stop "$service" || echo "Failed to stop $service."
    fi
done
