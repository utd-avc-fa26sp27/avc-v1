# Compile only the hardware-independent NDEF parser from M5Unit-NFC for native tests.
Import("env")
import os

libdeps = os.path.join(env.subst("$PROJECT_LIBDEPS_DIR"), env.subst("$PIOENV"))
lib_src = os.path.join(libdeps, "M5Unit-NFC", "src")
util_src = os.path.join(libdeps, "M5Utility", "src")
if not (os.path.isdir(lib_src) and os.path.isdir(util_src)):
    raise SystemExit("M5Unit-NFC not downloaded yet - run `pio pkg install` in NFC_UnitTests first")

env.Append(CPPPATH=[lib_src, util_src])
env.BuildSources(os.path.join("$BUILD_DIR", "m5ndef"), lib_src, src_filter="-<*> +<nfc/ndef/*.cpp>")
