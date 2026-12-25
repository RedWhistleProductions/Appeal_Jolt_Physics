# Android Jolt Physics

The Android branch builds the existing Appeal Physics interpreter module and real
Jolt Physics 5.6.0 plugin from source. No desktop DLL or Linux host library is
copied into an APK. Keep the Android build output separate from desktop outputs.

Use the pinned Jolt source prepared by the existing plugin dependency workflow
(`.deps/jolt/source`; source identity recorded in `.deps/jolt/SOURCE.json`).
The existing third-party Jolt license must travel with the APK.

Standalone build (Git Bash, from the Appeal repo, using SDK/NDK already installed):

```bash
SDK="$HOME/AppData/Local/AppealAndroidToolchain/Sdk"
CM="$SDK/cmake/3.22.1/bin/cmake.exe"
NDK="$SDK/ndk/28.2.13676358"
for abi in arm64-v8a x86_64; do
  "$CM" -S Plugins/Physics/Appeal_Jolt_Physics/Packaging/Android \
    -B "Obj/AndroidPhysics/$abi" -G Ninja \
    "-DCMAKE_MAKE_PROGRAM=$SDK/cmake/3.22.1/bin/ninja.exe" \
    "-DCMAKE_TOOLCHAIN_FILE=$NDK/build/cmake/android.toolchain.cmake" \
    "-DANDROID_ABI=$abi" -DANDROID_PLATFORM=android-26 \
    -DANDROID_STL=c++_shared -DCMAKE_BUILD_TYPE=Release
  "$CM" --build "Obj/AndroidPhysics/$abi" --parallel 3
done
```

APK assembly can instead use:

```cmake
add_subdirectory("${ROOT}/Plugins/Physics/Appeal_Jolt_Physics/Packaging/Android" AndroidPhysics)
```

The two targets are `Appeal_Module_Physics` and `Appeal_Jolt_Physics`.
Their shared libraries `libAppeal_Module_Physics.so` and
`libAppeal_Jolt_Physics.so` are emitted at the root CMake binary directory.
Jolt is linked statically into the plugin; the APK requires the Android shared
libc++ runtime and system liblog/libdl/libm/libc only. The Android module
loader admits APK-packaged native plugins only.

CPU physics is enabled; debug rendering, optional compute backends, profiler,
and optional x86 vector ISA features are disabled for portability. This is not
an Android renderer. It preserves the existing body, shape, collision, query,
gravity/force/impulse, and fixed-step interfaces. The desktop branches, Makefiles
and installed desktop compiled outputs are unaffected.

## Verification

NDK r28c/API 26/Release cross-builds completed for ARM64 and x86_64, with
architecture and required exported symbols checked using llvm-readelf and
llvm-nm. Android runtime execution is a separate check and must not be inferred
from successful ELF compilation. ARMv7 isn't part of this graphics preview.

`Physics_Smoke.Appeal` is an actual script using the normal interpreter:

* Gravity and capsule/floor contact: rest Y approximately 0.9.
* Jump/landing: peak Y between 2.1 and 3.0, grounding restored.
* Wall collision: X between 2.3 and 2.8 and contact reported.
* Expected terminal marker: `ANDROID_JOLT_PHYSICS_PASS`.

The smoke passed with the existing desktop runtime before Android packaging,
including measured rest Y=0.900000, peak Y=2.571287, wall X=2.730000.
It also exercises load, body removal, and interpreter cleanup. Run it on Android
after installing both native libraries. Physical tablet results are recorded by
the Android integration test, not by this standalone build.
