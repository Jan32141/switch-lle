#!/bin/sh
# Build switch-lle.apk (64-bit ARM phones, Android 8.0+).
#
# Needs: Rust with the aarch64-linux-android target
# (rustup target add aarch64-linux-android), the Android NDK, and the SDK's
# build-tools (aapt2, zipalign, apksigner) and a platform's android.jar,
# plus Java (keytool) and python3. Point at them with:
#   ANDROID_NDK=<ndk dir> BUILD_TOOLS=<build-tools/34.x dir> ANDROID_JAR=<android.jar> ./build.sh
# The APK is signed with a key made for this (android/debug.keystore, not
# in git); keep it to install updates over an earlier build.
set -eu
cd "$(dirname "$0")"
: "${ANDROID_NDK:?set ANDROID_NDK}" "${BUILD_TOOLS:?set BUILD_TOOLS}" "${ANDROID_JAR:?set ANDROID_JAR}"
HOST=$(ls "$ANDROID_NDK/toolchains/llvm/prebuilt" | head -n1)
export CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER="$ANDROID_NDK/toolchains/llvm/prebuilt/$HOST/bin/aarch64-linux-android26-clang"
# 16 KiB pages (Android 15 phones that use them) as well as 4 KiB.
export CARGO_TARGET_AARCH64_LINUX_ANDROID_RUSTFLAGS="-C link-arg=-Wl,-z,max-page-size=16384"

# The demo the app starts with (lleix).
make -C ../os -s
cargo build --release --target aarch64-linux-android

OUT=build
rm -rf "$OUT" && mkdir -p "$OUT"
"$BUILD_TOOLS/aapt2" link -o "$OUT/base.apk" --manifest AndroidManifest.xml -I "$ANDROID_JAR"
python3 - "$OUT/base.apk" target/aarch64-linux-android/release/libswitchlle.so <<'PY'
import sys, zipfile
# The native library (unpacked on install: extractNativeLibs).
with zipfile.ZipFile(sys.argv[1], "a") as z:
    z.write(sys.argv[2], "lib/arm64-v8a/libswitchlle.so", compress_type=zipfile.ZIP_STORED)
PY
"$BUILD_TOOLS/zipalign" -f -p 4 "$OUT/base.apk" "$OUT/aligned.apk"
if [ ! -f debug.keystore ]; then
    keytool -genkeypair -keystore debug.keystore -storepass android -keypass android \
        -alias switchlle -keyalg RSA -keysize 2048 -validity 10000 -dname "CN=switch-lle" >/dev/null
fi
"$BUILD_TOOLS/apksigner" sign --ks debug.keystore --ks-pass pass:android --key-pass pass:android \
    --out switch-lle.apk "$OUT/aligned.apk"
echo "android/switch-lle.apk"
