#!/bin/bash
#
# Collects the Windows build of jasterix_client with its runtime DLLs into jasterix_deploy in the
# build folder (paths as in win_build.sh), the Windows counterpart of the jASTERIX AppImage
# (deploy_jasterix.sh). As the AppImage, it holds no definitions: these are released as
# jasterix_definitions.zip.
#
#   jasterix_client.exe, *.dll   executable and runtime libraries
#   LICENSE                      jASTERIX licence
#
# DLLs that nothing imports are removed (win_unused_dlls.py). The remaining imports are
# Windows system DLLs only.
#
# Usage (inside the container, after win_build.sh jasterix): win_deploy_jasterix.sh [--zip]
#   --zip  jASTERIX_client_v<version>_win64.zip in the build folder, with the folder
#          jASTERIX_client_v<version>_win64

set -e

: "${OS_NAME:?OS_NAME is not set, rebuild the image with ./build_docker.sh win_deb12}"

BASE=${WORKSPACE_BASE:-/app/workspace}
COMPASS_SRC=$BASE/compass
JASTERIX_SRC=$BASE/jasterix
OUT=$COMPASS_SRC/build_$OS_NAME

INSTALL=$OUT/jasterix_install
DEPLOY=$OUT/jasterix_deploy
STRIP=x86_64-w64-mingw32-strip

ZIP=0
for arg in "$@"; do
    case "$arg" in
        --zip) ZIP=1 ;;
        *)     echo "unknown option $arg"; exit 1 ;;
    esac
done

rm -rf "$DEPLOY"
mkdir -p "$DEPLOY"

$STRIP -o "$DEPLOY/jasterix_client.exe" "$INSTALL/bin/jasterix_client.exe"
$STRIP -o "$DEPLOY/libjasterix.dll" "$INSTALL/lib/libjasterix.dll"

# runtime of the MinGW toolchain (libssp: stack protection, needed by TBB)
cp "$MINGW_GCC_DLL_DIR/libstdc++-6.dll" "$MINGW_GCC_DLL_DIR/libgcc_s_seh-1.dll" \
   "$MINGW_GCC_DLL_DIR/libssp-0.dll" "$MINGW_SYS_DLL_DIR/libwinpthread-1.dll" "$DEPLOY/"

# libraries built in the image, the unused ones are removed below
cp "$WIN64_PREFIX"/bin/*.dll "$DEPLOY/"

cp "$JASTERIX_SRC/LICENSE" "$DEPLOY/"

python3 "$COMPASS_SRC/docker/win_unused_dlls.py" "$DEPLOY" --remove | tail -1

# every import must be a DLL of the folder or a Windows system DLL
echo "imports not in the folder (Windows system DLLs expected):"
for f in "$DEPLOY"/*.exe "$DEPLOY"/*.dll; do
    x86_64-w64-mingw32-objdump -p "$f" | awk '/DLL Name:/ {print tolower($3)}'
done | sort -u | while read -r dll; do
    [ -e "$DEPLOY/$dll" ] || ls "$DEPLOY" | grep -qix "$dll" || echo "  $dll"
done

echo "deployed to $DEPLOY"
du -sh "$DEPLOY"

if [ $ZIP == 1 ]; then
    VERSION=$(grep -oP 'CPACK_PACKAGE_VERSION_(MAJOR|MINOR|PATCH) "\K[0-9]+' "$JASTERIX_SRC/CMakeLists.txt" \
              | paste -sd.)
    NAME="jASTERIX_client_v${VERSION}_win64"
    STAGE=$OUT/zip_stage_jasterix
    rm -rf "$STAGE" "$OUT/$NAME.zip"
    mkdir -p "$STAGE"
    ln -s "$DEPLOY" "$STAGE/$NAME"
    (cd "$STAGE" && 7z a -tzip -mx=7 -l "$OUT/$NAME.zip" "$NAME" > /dev/null)
    rm -rf "$STAGE"
    echo "zip file $OUT/$NAME.zip"
    ls -la "$OUT/$NAME.zip"
fi
