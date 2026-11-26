#!/bin/sh
. /home/user1/px4-build/task035-w1h-a2/build/scumaker_pilotpi_arm64/bin/px4-alias.sh "$1"
_set() {
    case "$1" in
        +*|-*) command set "$@" ;;
        R) R="/home/user1/px4-build/task028-runs/task035-mx-mx-b04-C0-a1-20260929T100059Z/" ;;
        *) export "$1=$2" ;;
    esac
}
param select /home/user1/px4-build/task028-runs/task035-mx-mx-b04-C0-a1-20260929T100059Z/eeprom/params.bson || exit 1
param set SYS_AUTOSTART 1001 || exit 1
param set SYS_HITL 1 || exit 1
param set EKF2_MULTI_IMU 1 || exit 1
param set EKF2_PREDICT_US 40000 || exit 1
param set IMU_GYRO_RATEMAX 800 || exit 1
param set SENS_IMU_MODE 0 || exit 1
param set THR_MDL_FAC 1.0 || exit 1
param set COM_OBL_RC_ACT 4.0 || exit 1
param set SYS_PARAM_VER 1 || exit 1
param save || exit 1
. /home/user1/px4-build/task028-runs/task035-mx-mx-b04-C0-a1-20260929T100059Z/etc/init.d/rcS "$1" || exit 1
: > /home/user1/px4-build/task028-runs/task035-mx-mx-b04-C0-a1-20260929T100059Z/startup_complete
