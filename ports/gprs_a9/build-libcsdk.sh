#!/bin/bash
set -e

######################## 1 ################################
# check path
curr_path_abs=$(cd `dirname $0`; pwd)
curr_folder_name="${curr_path_abs##*/}"
echo $curr_path_abs
if [[ "${curr_folder_name}" != "gprs_a9" ]]; then
    echo "Plese exec build.sh in gprs_a9 folder"
    exit 1
fi

######################### 2 ###############################
# check parameters
CFG_RELEASE=debug
if [[ "$1xx" == "releasexx" ]]; then
    CFG_RELEASE=release
fi

# Fast path: the C SDK library was already generated (by an earlier run of
# this script) — skip the long genlib rebuild. Delete
# lib/GPRS_C_SDK/hex/libcsdk/libcsdk_${CFG_RELEASE}.a to force a rebuild.
if [[ -f "../../lib/GPRS_C_SDK/hex/libcsdk/libcsdk_${CFG_RELEASE}.a" ]]; then
    echo ">> CSDK lib already generated, skipping"
    exit 0
fi


###########################################################

function apply_patches()
{
    # патчим платформенный lod; в клоне форка он лежит в superproject
    # (platform_lod/), в старой раскладке — в сабмодуле SDK
    local lod_super="../../micropython-a9g/ports/gprs_a9/platform_lod/SW_V2131_csdk.lod"
    local lod_sub="../../lib/GPRS_C_SDK/platform/csdk/debug/SW_V2131_csdk.lod"
    local lod_target=""
    if [[ -f "$lod_super" ]]; then
        lod_target="$lod_super"
    elif [[ -f "$lod_sub" ]]; then
        lod_target="$lod_sub"
    else
        echo ">> platform lod not found, skip patch"
        return 0
    fi
    echo ">> patching csdk lod: $lod_target"
    ./libcsdk-patches/patch-lod.py "$lod_target"
}

function generate_CSDK_lib()
{
    echo ">> Generate CSDK lib now"
    cd ../../  #root path of micropython project
    cd lib/GPRS_C_SDK/platform/tools/genlib
    chmod +x genlib.sh
    PATH=$PATH:$curr_path_abs/../../lib/csdtk42-linux/bin
    export LD_LIBRARY_PATH=$curr_path_abs/../../lib/csdtk42-linux/lib:$curr_path_abs/../../lib/csdtk42-linux/lib32:$LD_LIBRARY_PATH
    ./genlib.sh ${CFG_RELEASE}
    cd ../../../../../
    if [[ -f "lib/GPRS_C_SDK/hex/libcsdk/libcsdk_${CFG_RELEASE}.a" ]]; then
        echo ">> Geneate CSDK lib compelte"
    else
        echo ">> Generate CSDK lib fail, please check error"
        exit 1
    fi
    cd ${curr_path_abs}
}

apply_patches
generate_CSDK_lib

