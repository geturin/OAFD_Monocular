#!/usr/bin/env bash
# Build upstream sources outside the catkin source tree. No system-wide CMake installs.
set -euo pipefail
WS=${OAFD_WS:-$HOME/oafd_ws}
jobs=${JOBS:-2}
device=${TORCH_BUILD:-cpu}
cache=${OAFD_CACHE:-$WS/cache}
mkdir -p "$WS"/{src,vendor} "$cache"
cd "$WS/vendor"
prefix=$PWD

fetch() {
    local name=$1 sha=$2 url=$3
    if [[ ! -f "$cache/$name" ]]; then
        curl --fail --location --silent --show-error --retry 4 "$url" -o "$cache/$name.part"
        echo "$sha  $cache/$name.part" | sha256sum --check
        mv "$cache/$name.part" "$cache/$name"
    else
        echo "$sha  $cache/$name" | sha256sum --check
    fi
}

source_tree() {
    local name=$1 repo=$2 revision=$3 sha=$4
    if [[ -f "$name/.oafd-revision" ]] && [[ $(cat "$name/.oafd-revision") == "$revision" ]]; then
        return
    fi
    fetch "$name.tar.gz" "$sha" "https://codeload.github.com/$repo/tar.gz/$revision"
    mkdir -p "$name"
    tar -xzf "$cache/$name.tar.gz" --strip-components=1 -C "$name" \
        --exclude='*/Examples' --exclude='*/evaluation'
    echo "$revision" > "$name/.oafd-revision"
}

source_tree Pangolin stevenlovegrove/Pangolin dd801d244db3a8e27b7fe8020cd751404aa818fd \
    fc6ca7773e187ceee2a9563bf97bcfdc5797c3b82fc92f88593a264d9c1ec044
source_tree ORB_SLAM3 UZ-SLAMLab/ORB_SLAM3 a80b4677009e673b9939a7e91e6ea7bcb5090294 \
    5a958b388a77b180d627f977fd485e73a0ef5182ecd217c95fc15837f354e069
source_tree ego-planner ZJU-FAST-Lab/ego-planner bfda51284c8c1b476043255a8145ef925a3778a5 \
    848e6cbe403a4a0e0cf44a30704ad47535a076c958c77ca551391040fb6fb573

if [[ ! -f model-small-traced.pt ]]; then
    fetch model-small-traced.pt 3076e3ec2bcc781520ec5be07380d4324a855f6a1a3b32a1578a4731e12c58b1 \
        https://github.com/isl-org/MiDaS/releases/download/v2_1/model-small-traced.pt
    cp "$cache/model-small-traced.pt" .
fi

case "$device" in
    cpu) sha=618ca54eef82a1dca46ff1993d5807d9c0deb0bae147da4974166a147cb562fa ;;
    cu124) sha=08552b1d13de1389d01c64aaa5e2c6c5092f922618b0d32ccff8ed9099d75735 ;;
    *) echo 'TORCH_BUILD must be cpu or cu124' >&2; exit 2 ;;
esac
archive=libtorch-2.5.1-$device.zip
if [[ ! -f "$device/.unpacked-$sha" ]]; then
    fetch "$archive" "$sha" \
        "https://download.pytorch.org/libtorch/$device/libtorch-cxx11-abi-shared-with-deps-2.5.1%2B$device.zip"
    unzip -oq "$cache/$archive" -d "$device"
    touch "$device/.unpacked-$sha"
fi

if [[ ! -f pangolin/lib/libpangolin.so ]]; then
    cmake -S Pangolin -B Pangolin/build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$prefix/pangolin" -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF \
        -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF -DBUILD_PYPANGOLIN_MODULE=OFF \
        -DBUILD_PANGOLIN_FFMPEG=OFF -DBUILD_PANGOLIN_OPENEXR=OFF
    cmake --build Pangolin/build --target install -j "$jobs"
fi

cd "$prefix/ORB_SLAM3"
if [[ ! -f Vocabulary/ORBvoc.txt ]]; then tar -xf Vocabulary/ORBvoc.txt.tar.gz -C Vocabulary; fi
if [[ ! -f lib/libORB_SLAM3.so ]]; then
    # Prevent host-specific Eigen alignment / instruction mismatches in portable images.
    sed -i 's/-march=native//g; s/-std=c++11/-std=c++14/g' \
        CMakeLists.txt Thirdparty/{DBoW2,g2o}/CMakeLists.txt
    sed -i '/^### Build examples/,$d' CMakeLists.txt
    # Focal ships OpenCV 4.2, before cv::Matx / scalar was available.
    sed -i 's@get_minor<3,1>(0,0) / x3D_h(3)@get_minor<3,1>(0,0) * (1.f / x3D_h(3))@' \
        src/LocalMapping.cc src/CameraModels/KannalaBrandt8.cpp
    cmake -S Thirdparty/DBoW2 -B Thirdparty/DBoW2/build -DCMAKE_BUILD_TYPE=Release
    cmake --build Thirdparty/DBoW2/build -j "$jobs"
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$prefix/pangolin"
    cmake --build build --target g2o -j "$jobs"
    cmake --build build --target ORB_SLAM3 -j "$jobs"
fi

cd "$prefix/ego-planner/src"
# Only the planner and its messages are needed. Keep the upstream simulator out of catkin.
if ! grep -q '<build_depend>quadrotor_msgs' planner/plan_manage/package.xml; then
    sed -i '/<build_depend>plan_env/i\  <build_depend>quadrotor_msgs</build_depend>' planner/plan_manage/package.xml
    sed -i '/add_dependencies(traj_server /s/)$/ quadrotor_msgs_generate_messages_cpp)/' planner/plan_manage/CMakeLists.txt
    sed -i 's/-Wall -g/-Wall/g' planner/*/CMakeLists.txt
fi
for package in planner/* uav_simulator/Utils/quadrotor_msgs; do
    [[ -f "$package/package.xml" ]] || continue
    link="$WS/src/${package##*/}"
    if [[ ! -e "$link" ]]; then ln -s "$PWD/$package" "$link"; fi
    [[ "$link" -ef "$package" ]] || { echo "Conflicting catkin package $link" >&2; exit 1; }
done
