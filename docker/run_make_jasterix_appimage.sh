#!/bin/bash
#
# jASTERIX client AppImage in the compass/build_alma8 container (glibc 2.28): build and install
# jASTERIX (build_jasterix.sh), then package it (deploy_jasterix.sh). Works over SSH without a TTY.
#
# Usage (in the docker folder): run_make_jasterix_appimage.sh [--clean]
#
# Result: ../../jasterix/jASTERIX_client_alma8-x86_64.AppImage, jasterix_definitions.zip, analyze.zip

# exit when any command fails
set -e

CLEAN=${1:+"$1"}

docker run --rm --user $(id -u):$(id -g) -v $PWD/../../..:/app compass/build_alma8 \
    bash -c "./build_jasterix.sh $CLEAN && ./deploy_jasterix.sh"
