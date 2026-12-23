#!/bin/bash

# exit when any command fails
set -e

echo "os: '$OS_NAME'"

ASAN=0
for arg in "$@"; do
    case "$arg" in
        --asan) ASAN=1 ;;
    esac
done

export ARCH=x86_64
export QT_SELECT=5

cd ${WORKSPACE_BASE:-/app/workspace}/compass/
rm -rf appimage/appdir/*/ # deletes all subfolders
mkdir -p appimage/appdir/bin/

#cp /usr/bin/compass_client appimage/appdir/bin/
mkdir -p appimage/appdir/lib/
#cp /usr/lib/libcompass.a appimage/appdir/lib/

cp -r /usr/lib/osgPlugins-3.6.5 appimage/appdir/lib/ 2>/dev/null || true
cp -r /usr/lib/x86_64-linux-gnu/osgPlugins-3.6.5 appimage/appdir/lib/ 2>/dev/null || true
cp -r /usr/lib64/osgPlugins-3.6.5/ appimage/appdir/lib/ 2>/dev/null || true
cp /usr/lib64/libosgEarth* appimage/appdir/lib/ 2>/dev/null || true
# LERC, needed by the osgdb_lerc plugin (nothing else links it)
cp -P /usr/lib/libLerc.so* appimage/appdir/lib/ 2>/dev/null || true
# the plugin has no RUNPATH => would only find a libLerc installed on the host
patchelf --set-rpath '$ORIGIN/..' appimage/appdir/lib/osgPlugins-3.6.5/osgdb_lerc.so

# PROJ data (proj.db) of the bundled libproj, PROJ_DATA / PROJ_LIB set by compass_client. The host's
# proj.db of a different PROJ version cannot be read (osgEarth then crashes on a null SRS).
cp -r /usr/share/proj appimage/appdir/proj

# plugin modules: nothing has them as DT_NEEDED, so linuxdeploy does not find them; copied in here, their
# dependencies are bundled via --deploy-deps-only below
LINUXDEPLOY_PLUGINS=()
if [[ -d /usr/lib/compass_plugins ]]; then
    mkdir -p appimage/appdir/usr/lib/
    cp -r /usr/lib/compass_plugins appimage/appdir/usr/lib/
    LINUXDEPLOY_PLUGINS+=(--deploy-deps-only=${WORKSPACE_BASE:-/app/workspace}/compass/appimage/appdir/usr/lib/compass_plugins)
fi

mkdir -p appimage/appdir/compass/
cp -r data appimage/appdir/compass/
cp -r conf appimage/appdir/compass/
cp -r presets appimage/appdir/compass/

mkdir -p appimage/appdir/lib

export EXTRA_QT_PLUGINS="iconengines"
# offscreen platform for --headless (no display), next to the default libqxcb.so
export EXTRA_PLATFORM_PLUGINS="libqoffscreen.so"
export APPIMAGE_EXTRACT_AND_RUN=1
export DEPLOY_GTK_VERSION=3

export NO_STRIP=1

# When building with AddressSanitizer, the compass binaries dynamically link
# against libasan.so.<N> (N depends on the GCC version used in the build image).
# linuxdeploy's default excludelist skips libasan, so force-include it explicitly
# or the AppImage fails to launch with "cannot open shared object file: libasan.so.<N>".
#
# Resolve the actual path via ldd on the built binary - authoritative across any
# GCC version (8 → libasan.so.5, 10 → .so.6, 12+ → .so.8).
LINUXDEPLOY_EXTRA=()

# jASTERIX installs its shared library to /usr/lib in the container (during the build, after
# the image was created). On AlmaLinux /usr/lib is not a default library path and the ldconfig
# cache of the image does not contain the library, so linuxdeploy would not find it.
export LD_LIBRARY_PATH=/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

if [[ $ASAN -eq 1 ]]; then
    LIBASAN_PATH=$(ldd /usr/bin/compass_client 2>/dev/null | awk '/libasan/ {print $3; exit}')
    if [[ -n "$LIBASAN_PATH" && -f "$LIBASAN_PATH" ]]; then
        echo "AppImage bundling libasan: $LIBASAN_PATH"
        LINUXDEPLOY_EXTRA+=(--library="$LIBASAN_PATH")
    else
        echo "ERROR: ASAN=1 but ldd /usr/bin/compass_client shows no libasan link - the binary was not built with -fsanitize=address"
        exit 1
    fi
fi

cd ${WORKSPACE_BASE:-/app/workspace}/compass/docker/linuxdeploy/
./linuxdeploy-x86_64.AppImage --appdir ${WORKSPACE_BASE:-/app/workspace}/compass/appimage/appdir --executable=/usr/bin/compass_handler --executable=/usr/bin/compass_client --desktop-file=${WORKSPACE_BASE:-/app/workspace}/compass/appimage/compass.desktop --plugin qt --plugin gtk --icon-file ${WORKSPACE_BASE:-/app/workspace}/compass/appimage/ats.png --output appimage "${LINUXDEPLOY_PLUGINS[@]}" "${LINUXDEPLOY_EXTRA[@]}"

mv COMPASS-x86_64.AppImage ${WORKSPACE_BASE:-/app/workspace}/compass/COMPASS_$OS_NAME-x86_64.AppImage

cd ${WORKSPACE_BASE:-/app/workspace}/compass/docker


