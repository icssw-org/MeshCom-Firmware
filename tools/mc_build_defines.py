"""PlatformIO pre-script (AU-D10, #1187): every env gets MC_ENV_NAME (the env
name, used to pick the release asset) and MC_BUILD_TAG (empty for local
builds; the release build exports MC_BUILD_TAG=vX.YYz[.MM.DD] before
`pio run`). Wired once in the top-level [env] section of platformio.ini; an
env with its own extra_scripts does not inherit it, so code must default both
macros with #ifndef."""

import os

Import("env")  # noqa: F821  (SCons builtin)

env.Append(  # noqa: F821
    CPPDEFINES=[
        ("MC_ENV_NAME", env.StringifyMacro(env["PIOENV"])),  # noqa: F821
        ("MC_BUILD_TAG", env.StringifyMacro(os.environ.get("MC_BUILD_TAG", ""))),  # noqa: F821
    ]
)

# Fork builds only: MC_AU_DEV_CHANNEL=1 (fork CI, local fork builds) compiles the
# Auto Update dev channel (DK5EN releases, src/fw_update.h). Unset = prod only.
if os.environ.get("MC_AU_DEV_CHANNEL") == "1":
    env.Append(CPPDEFINES=["MC_AU_DEV_CHANNEL"])  # noqa: F821

# Bench only (OTA-LOWHEAP-01 / AU-30): MC_AU_TEST=1 compiles `--update forget` and
# `--update unstage` into a normal (non-INSTRUMENT) build, so repeated Auto Update
# download runs need no reflash between runs. Never set in CI or release builds.
if os.environ.get("MC_AU_TEST") == "1":
    env.Append(CPPDEFINES=["MC_AU_TEST"])  # noqa: F821

# 4 MB ESP32 boards: sscanf() is linked as siscanf(), the same without float formats (9 kB; siscanf is in the image anyway, tzset uses
# it). The sources read floats with scanNum() (src/scan_num.h). The same for
# printf() to a stream (13 kB), used by ESP_LOG and three plain texts of ours; Serial.printf() and snprintf() are other functions and
# keep floats. Not on the 16 MB T-Deck family and the T5, which have the room and more libraries.
if env.PioPlatform().name == "espressif32" and not env["PIOENV"].startswith(("t_deck", "t5_")):  # noqa: F821
    env.Append(LINKFLAGS=["-Wl,--defsym=sscanf=siscanf", "-Wl,--defsym=_vfprintf_r=_vfiprintf_r"])  # noqa: F821
