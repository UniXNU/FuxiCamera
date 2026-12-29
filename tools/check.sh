#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BUILD="${TMPDIR:-/tmp}/fuxicamera-check-$$"
trap 'rm -rf "$BUILD"' EXIT
mkdir -p "$BUILD"

CC="${CC:-cc}"
CXX="${CXX:-c++}"
SAN_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer"
CFLAGS="-std=c11 -O1 -g -Wall -Wextra -Werror -Wshadow -Wconversion -Wsign-conversion -I$ROOT/include $SAN_FLAGS"
CXXFLAGS="-std=c++20 -O1 -g -Wall -Wextra -Werror -Wshadow -I$ROOT/include -I$ROOT/kernel -I$ROOT/tests/kernel-stub -DQCOM_CAM_HOST_STUB $SAN_FLAGS"

CORE_SRCS=(
  "$ROOT/src/QcomCamHw.c"
  "$ROOT/src/QcomCamSmmu.c"
  "$ROOT/src/QcomCamCdm.c"
  "$ROOT/src/QcomCamIcpHfi.c"
  "$ROOT/src/QcomCamIpeBps.c"
  "$ROOT/src/QcomCamCci.c"
  "$ROOT/src/QcomCamCsiphy.c"
  "$ROOT/src/QcomCamCsid.c"
  "$ROOT/src/QcomCamVfe.c"
  "$ROOT/src/QcomCamIfe780.c"
  "$ROOT/src/QcomCamSensor.c"
  "$ROOT/src/QcomCamFocus.c"
  "$ROOT/src/QcomCamIsp.c"
  "$ROOT/src/QcomCamIspWorkers.c"
  "$ROOT/src/QcomCamPipeline.c"
  "$ROOT/src/QcomCamJpeg.c"
  "$ROOT/src/FuxiAppleH16Abi.c"
)

echo "[1/2] Compiling and running host unit tests (ASan + UBSan + -Werror)..."
for t in cam_cci_host cam_csiphy_host cam_csid_vfe_host cam_smmu_cdm_host cam_ife780_host cam_icp_ipe_host cam_isp_host cam_focus_host cam_fuxi_host h16_camin_abi_host; do
  "$CC" $CFLAGS "${CORE_SRCS[@]}" "$ROOT/tests/$t.c" -o "$BUILD/$t"
  "$BUILD/$t"
done

"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamHw.c" -o "$BUILD/hw.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamSmmu.c" -o "$BUILD/smmu.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamCdm.c" -o "$BUILD/cdm.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamIcpHfi.c" -o "$BUILD/icp_hfi.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamIpeBps.c" -o "$BUILD/ipe_bps.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamCci.c" -o "$BUILD/cci.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamCsiphy.c" -o "$BUILD/csiphy.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamCsid.c" -o "$BUILD/csid.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamVfe.c" -o "$BUILD/vfe.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamIfe780.c" -o "$BUILD/ife780.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamSensor.c" -o "$BUILD/sensor.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamFocus.c" -o "$BUILD/focus.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamIsp.c" -o "$BUILD/isp.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamPipeline.c" -o "$BUILD/pipeline.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/QcomCamJpeg.c" -o "$BUILD/jpeg.o"
"$CC" -std=c11 -O1 -g -Wall -Wextra -Werror -I"$ROOT/include" $SAN_FLAGS -c "$ROOT/src/FuxiAppleH16Abi.c" -o "$BUILD/h16abi.o"
"$CXX" $CXXFLAGS \
  "$BUILD/hw.o" "$BUILD/smmu.o" "$BUILD/cdm.o" "$BUILD/icp_hfi.o" "$BUILD/ipe_bps.o" \
  "$BUILD/cci.o" "$BUILD/csiphy.o" "$BUILD/csid.o" "$BUILD/vfe.o" "$BUILD/ife780.o" \
  "$BUILD/sensor.o" "$BUILD/focus.o" "$BUILD/isp.o" "$BUILD/pipeline.o" "$BUILD/jpeg.o" \
  "$ROOT/kernel/QcomCameraDarwin.cpp" "$ROOT/tests/cam_darwin_host.cpp" \
  -o "$BUILD/cam_darwin_host"
"$BUILD/cam_darwin_host"
"$CXX" $CXXFLAGS \
  "$BUILD/hw.o" "$BUILD/smmu.o" "$BUILD/cdm.o" "$BUILD/icp_hfi.o" "$BUILD/ipe_bps.o" \
  "$BUILD/cci.o" "$BUILD/csiphy.o" "$BUILD/csid.o" "$BUILD/vfe.o" "$BUILD/ife780.o" \
  "$BUILD/sensor.o" "$BUILD/focus.o" "$BUILD/isp.o" "$BUILD/pipeline.o" "$BUILD/jpeg.o" "$BUILD/h16abi.o" \
  "$ROOT/kernel/QcomCameraDarwin.cpp" "$ROOT/tests/h16_protocol_host.cpp" \
  -o "$BUILD/h16_protocol_host"
"$BUILD/h16_protocol_host"
"$CXX" $CXXFLAGS \
  "$BUILD/hw.o" "$BUILD/smmu.o" "$BUILD/cdm.o" "$BUILD/icp_hfi.o" "$BUILD/ipe_bps.o" \
  "$BUILD/cci.o" "$BUILD/csiphy.o" "$BUILD/csid.o" "$BUILD/vfe.o" "$BUILD/ife780.o" \
  "$BUILD/sensor.o" "$BUILD/focus.o" "$BUILD/isp.o" "$BUILD/pipeline.o" "$BUILD/jpeg.o" "$BUILD/h16abi.o" \
  "$ROOT/kernel/QcomCameraDarwin.cpp" "$ROOT/tests/h16_camin_zc_host.cpp" \
  -o "$BUILD/h16_camin_zc_host"
"$BUILD/h16_camin_zc_host"

echo "[2/2] Freestanding arm64e kernel compile (-mgeneral-regs-only) & section placement check..."
if [[ "$(uname -s)" == "Darwin" ]]; then
  KCFLAGS="-arch arm64e -std=c11 -Oz -Wall -Wextra -Werror -mgeneral-regs-only -fno-builtin -fno-common -DKERNEL -DXNU_KERNEL_PRIVATE -I$ROOT/include"
  KCXXFLAGS="-arch arm64e -std=gnu++2b -Oz -Wall -Wextra -Werror -mgeneral-regs-only -fno-builtin -fno-common -fno-exceptions -fno-rtti -fc++-static-destructors=none -DKERNEL -DXNU_KERNEL_PRIVATE -I$ROOT/include -I$ROOT/kernel -I$ROOT/tests/kernel-stub"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamSensor.c" -o "$BUILD/k_sensor.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamCsiphy.c" -o "$BUILD/k_csiphy.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamIsp.c" -o "$BUILD/k_isp.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamIspWorkers.c" -o "$BUILD/k_isp_workers.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamFocus.c" -o "$BUILD/k_focus.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamHw.c" -o "$BUILD/k_hw.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamSmmu.c" -o "$BUILD/k_smmu.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamCdm.c" -o "$BUILD/k_cdm.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamIcpHfi.c" -o "$BUILD/k_icp_hfi.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamIpeBps.c" -o "$BUILD/k_ipe_bps.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamCci.c" -o "$BUILD/k_cci.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamCsid.c" -o "$BUILD/k_csid.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamVfe.c" -o "$BUILD/k_vfe.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamIfe780.c" -o "$BUILD/k_ife780.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamPipeline.c" -o "$BUILD/k_pipeline.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/QcomCamJpeg.c" -o "$BUILD/k_jpeg.o"
  xcrun clang $KCFLAGS -c "$ROOT/src/FuxiAppleH16Abi.c" -o "$BUILD/k_h16abi.o"
  xcrun clang++ $KCXXFLAGS -c "$ROOT/kernel/QcomCameraDarwin.cpp" -o "$BUILD/k_darwin.o"
  xcrun clang++ $KCXXFLAGS -c "$ROOT/kernel/FuxiAppleH16CamIn.cpp" -o "$BUILD/k_h16camin.o"

  echo "--- Section sizes (must keep large tables in __DATA,__firmware, 0 B in __TEXT,__const, <=4 KiB __DATA_CONST on iOS KERNEL) ---"
  TOTAL_DC=0
  for obj in k_sensor.o k_csiphy.o k_smmu.o k_ife780.o k_icp_hfi.o k_ipe_bps.o k_isp.o k_focus.o k_hw.o k_cci.o k_vfe.o k_jpeg.o k_h16abi.o k_darwin.o; do
    xcrun size -m "$BUILD/$obj"
    TEXT_CONST=$(xcrun size -m "$BUILD/$obj" | awk '/Section \(__TEXT, __const\):/{print $4; exit}')
    FW_DATA=$(xcrun size -m "$BUILD/$obj" | awk '/Section \(__DATA, __firmware\):/{print $4; exit}')
    DC_DATA=$(xcrun size -m "$BUILD/$obj" | awk '/Section \(__DATA_CONST, __const\):/{print $4; exit}')
    TOTAL_DC=$((TOTAL_DC + ${DC_DATA:-0}))
    if [[ "${TEXT_CONST:-0}" != "0" ]]; then
      echo "ERROR: $obj placed ${TEXT_CONST} B in __TEXT,__const (expected 0)" >&2
      exit 1
    fi
    if [[ -z "${FW_DATA:-}" || "${FW_DATA}" == "0" ]]; then
      echo "ERROR: $obj placed 0 B in __DATA,__firmware" >&2
      exit 1
    fi
  done
  for obj in k_cdm.o k_csid.o k_isp_workers.o k_pipeline.o k_h16camin.o; do
    xcrun size -m "$BUILD/$obj"
    TEXT_CONST=$(xcrun size -m "$BUILD/$obj" | awk '/Section \(__TEXT, __const\):/{print $4; exit}')
    DC_DATA=$(xcrun size -m "$BUILD/$obj" | awk '/Section \(__DATA_CONST, __const\):/{print $4; exit}')
    TOTAL_DC=$((TOTAL_DC + ${DC_DATA:-0}))
    if [[ "${TEXT_CONST:-0}" != "0" ]]; then
      echo "ERROR: $obj placed ${TEXT_CONST} B in __TEXT,__const (expected 0)" >&2
      exit 1
    fi
  done
  echo "Total (__DATA_CONST, __const) across all 19 iOS KERNEL objects: ${TOTAL_DC} B"
  if [[ "$TOTAL_DC" -gt 4096 ]]; then
    echo "ERROR: total (__DATA_CONST, __const) = ${TOTAL_DC} B exceeds 4096 B budget (risks __LASTDATA_CONST overlap in V57AP fileset)" >&2
    exit 1
  fi
else
  echo "Skipping Darwin arm64e size check on $(uname -s); syntax-checking with cc/c++..."
  "$CC" -std=c11 -Oz -Wall -Wextra -Werror -fno-builtin -fno-common -I"$ROOT/include" -c "${CORE_SRCS[@]}"
  "$CXX" -std=c++20 -Oz -Wall -Wextra -Werror -fno-builtin -fno-common -fno-exceptions -fno-rtti -I"$ROOT/include" -I"$ROOT/kernel" -I"$ROOT/tests/kernel-stub" -c "$ROOT/kernel/QcomCameraDarwin.cpp" -o "$BUILD/k_darwin.o"
  "$CXX" -std=c++20 -Oz -Wall -Wextra -Werror -fno-builtin -fno-common -fno-exceptions -fno-rtti -DKERNEL -I"$ROOT/include" -I"$ROOT/kernel" -I"$ROOT/tests/kernel-stub" -c "$ROOT/kernel/FuxiAppleH16CamIn.cpp" -o "$BUILD/k_h16camin.o"
fi

echo "ALL CHECKS PASSED"
