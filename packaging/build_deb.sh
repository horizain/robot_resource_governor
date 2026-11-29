#!/usr/bin/env sh
set -eu

VERSION="${1:-0.1.0}"
ARCH="$(dpkg --print-architecture)"
ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
BUILD_DIR="${ROOT_DIR}/_build_deb"
STAGE_DIR="${BUILD_DIR}/pkg_root"
OUT_DEB="${ROOT_DIR}/robot-resource-governor_${VERSION}_${ARCH}.deb"

rm -rf "${BUILD_DIR}"
cmake -S "${ROOT_DIR}" -B "${BUILD_DIR}/cmake" \
  -DRRG_BUILD_ROS=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build "${BUILD_DIR}/cmake" -j"$(nproc)"
ctest --test-dir "${BUILD_DIR}/cmake" --output-on-failure
DESTDIR="${STAGE_DIR}" cmake --install "${BUILD_DIR}/cmake"

install -Dm644 "${ROOT_DIR}/systemd/robot-resource-governor.service" \
  "${STAGE_DIR}/etc/systemd/system/robot-resource-governor.service"
install -Dm644 "${ROOT_DIR}/config/governor.yaml" \
  "${STAGE_DIR}/etc/robot_resource_governor/governor.yaml"

mkdir -p "${STAGE_DIR}/DEBIAN"
cat << CTRL > "${STAGE_DIR}/DEBIAN/control"
Package: robot-resource-governor
Version: ${VERSION}
Section: utils
Priority: optional
Architecture: ${ARCH}
Maintainer: ruijianding <dingruijian2021@163.com>
Description: Embedded robot CPU topology, cgroup v2 and thermal shedding governor
 Standalone zero-ROS C++20 daemon and static library for embedded Linux robotics.
CTRL

dpkg-deb --build "${STAGE_DIR}" "${OUT_DEB}"
rm -rf "${BUILD_DIR}"
echo "Built package: ${OUT_DEB}"
