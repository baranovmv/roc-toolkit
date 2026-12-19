#! /usr/bin/env bash

set -euo pipefail

function print_msg() {
    printf '\033[1;34m%s\033[0m\n' "$*" 1>&2
}

function run_cmd() {
    print_msg "-- $*"
    "$@" || exit 1
}

function docker_cmd() {
    run_cmd docker run --rm -t --pull always \
           --platform "$docker_platform" \
           -w "$(pwd)" \
           -v "$(pwd):$(pwd)" \
           "$@"
}

build_image="ubuntu:22.04"
check_images=(
    debian:oldstable
    debian:stable
    ubuntu:22.04
    ubuntu:24.04
    ubuntu:26.04
    ubuntu:latest
)

cd "$(dirname "$0")/.."

action="${1:-}"
arch="${2:-}"

usage="usage: $0 [build|check] [amd64|arm64|armhf]"

case "$action" in
    ""|build|check|build_in_docker|check_in_docker)
        ;;
    *)
        echo "$usage" 1>&2
        exit 1
        ;;
esac

if [ -z "$arch" ]; then
    case "$(uname -m)" in
        x86_64)
            arch=amd64
            ;;
        aarch64|arm64)
            arch=arm64
            ;;
        armv7l)
            arch=armhf
            ;;
        *)
            echo "unsupported host architecture, specify one explicitly" 1>&2
            echo "$usage" 1>&2
            exit 1
            ;;
    esac
fi

# Non-native architectures are run via qemu-user (binfmt_misc must be set up).
case "$arch" in
    amd64)
        docker_platform="linux/amd64"
        ;;
    arm64)
        docker_platform="linux/arm64"
        ;;
    armhf)
        docker_platform="linux/arm/v7"
        ;;
    *)
        echo "$usage" 1>&2
        exit 1
        ;;
esac

if [ "$arch" = armhf ]; then
    build_image="debian:oldstable"
fi

if [ "$action" = "build" ] || [ "$action" = "" ] ; then
    run_cmd ./scripts/update_packages.py
    docker_cmd "$build_image" \
        scripts/make_deb.sh build_in_docker
    print_msg "Packages built."
fi

if [ "$action" = "check" ] || [ "$action" = "" ] ; then
    for image in "${check_images[@]}"; do
        if [ "$arch" = armhf ] && [[ "$image" == ubuntu:* ]]; then
            continue
        fi
        docker_cmd "$image" \
            scripts/make_deb.sh check_in_docker
    done
    print_msg "All checks passed."
fi

if [ "$action" = "build_in_docker" ]; then
    export DEBIAN_FRONTEND=noninteractive

    run_cmd apt-get update

    # debian/control requires debhelper >= 13, which ubuntu 20.04 ships only
    # in backports (it has debhelper 12); newer debian and ubuntu have it in main
    . /etc/os-release

    run_cmd apt-get install -y --no-install-suggests \
            build-essential debhelper devscripts dh-exec \
            $(grep -Po '(?<=Build-Depends:).*' debian/control \
                | egrep -o '[a-zA-Z][a-zA-Z0-9+-]+' | tr '\n' ' ')

    run_cmd apt-get clean

    run_cmd dpkg-buildpackage -b -rfakeroot -us -uc

    run_cmd mkdir -p dist
    run_cmd rm -f dist/*_"$(dpkg --print-architecture)".deb

    run_cmd mv ../*.deb dist
    run_cmd rm -f dist/*-dbgsym_*.deb

    run_cmd chown -R 1000:1000 dist
fi

if [ "$action" = "check_in_docker" ]; then
    export DEBIAN_FRONTEND=noninteractive

    run_cmd apt-get update

    deb_arch="$(dpkg --print-architecture)"

    run_cmd apt install -y --no-install-suggests \
        ./dist/libroc-dev_*_"${deb_arch}".deb \
        ./dist/libroc_*_"${deb_arch}".deb \
        ./dist/roc_*_"${deb_arch}".deb

    run_cmd dpkg -L libroc-dev libroc roc

    run_cmd roc-send --version
    run_cmd roc-recv --version
fi
