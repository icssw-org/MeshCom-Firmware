# download_meshcom.py - collects the MeshCom release assets for the online flasher
#
# What it does
# ------------
# Reads all releases of icssw-org/MeshCom-Firmware from the GitHub API and
# downloads their assets into one folder per board:
#
#   ./meshcom_fw/release/<tag>/<board>/      (normal releases)
#   ./meshcom_fw/prerelease/<tag>/<board>/   (pre-releases)
#
# An ESP32 board folder gets the files the online flasher writes:
#   firmware.bin    the board's app image          -> 0xC0000
#   bootloader.bin  bootloader-s3.bin, bootloader-s3-4.bin, bootloader-s3-16.bin
#                   or bootloader.bin (0x0 on ESP32-S3, 0x1000 on classic ESP32)
#   safeboot.bin    safeboot-s3.bin or safeboot.bin -> 0x10000
#   partitions.bin  partitions.bin (4 MB layout) or partitions-16MB.bin
#                   (16 MB layout)                  -> 0x8000
#   otadata.bin                                     -> 0xE000
# An nRF52 board folder gets the .uf2 or .zip file only.
# Files that already exist are not downloaded again.
#
# Verification
# ------------
# The release publishes only a few shared bootloader, safeboot and partition
# files, and the tables below map each board to one of them. A wrong mapping
# produces a board that does not boot after a web flash (example: the 4 MB
# EoRa-S3-400TB with the 8 MB bootloader of the Heltec V3). Therefore every
# ESP32 board folder is checked after the download. The board's own
# firmware.bin is the reference: PlatformIO writes the chip type and the
# flash size of the board definition into its header.
#
# Errors (the board is not delivered):
#   - a required file is missing
#   - a file is no valid ESP image (magic 0xE9) or no valid partition table
#   - bootloader or safeboot is built for another chip than the app
#     (ESP32 vs. ESP32-S3)
#   - the bootloader declares a larger flash than the app
#   - the partition table ends beyond the flash of the app or of the
#     bootloader (the app takes the flash size from the bootloader header),
#     or firmware.bin / safeboot.bin is larger than its partition
# Warning (the board is delivered anyway):
#   - a board built with the 16 MB partition layout gets the shared 4 MB
#     partitions.bin, because the release has no partitions-16MB.bin
#     (releases before it; no spiffs partition after a web flash)
#
# A board folder with an error is moved to ./meshcom_fw/invalid/<tag>/<board>/,
# so the online flasher never offers a broken combination and the files stay
# available for analysis. The next run downloads that board again. The script
# ends with exit code 1 if any board failed.
#
# Options
# -------
#   python3 download_meshcom.py
#       download all releases into ./meshcom_fw and verify every board
#   python3 download_meshcom.py --check [PATH]
#       verify only: check every board folder below PATH (default ./meshcom_fw),
#       download nothing and move nothing; exit code 1 if any board failed
#   python3 download_meshcom.py --help
#       show the options
#
# On Windows call it with "py" or "python" instead of "python3". Ctrl-C stops
# the script cleanly; a file that was being downloaded is removed, so the next
# run downloads it again. The release in progress is not checked then; the
# DOWNLOAD REPORT of every completed release has already been printed.

import urllib.request
import json
from pathlib import Path
import os.path
import argparse
import shutil
import struct
import sys

storage_dir = "."



release_url = 'https://api.github.com/repos/icssw-org/MeshCom-Firmware/releases'

def get_releases():
    with urllib.request.urlopen(release_url) as response:
        return json.loads(response.read())
    
def fetch(url, target_filename):
    """Download into <target>.part and rename it only when it is complete, so an
    interrupted download (Ctrl-C, network error) never leaves a truncated file
    that a later run would skip as "already exists"."""
    part_filename = target_filename + ".part"
    try:
        urllib.request.urlretrieve(url, part_filename)
        os.replace(part_filename, target_filename)
    finally:
        if os.path.isfile(part_filename):
            os.remove(part_filename)

def download_asset(assets,filename,target_filename):
    for asset in assets:
        if asset["name"] == filename:
            asset_url = asset["browser_download_url"]
            if os.path.isfile(target_filename):
                    print(target_filename +  " already exists -> skipping")
            else:
                    print(target_filename +  " downloading")
                    fetch(asset_url, target_filename)


def has_asset(assets, filename):
    return any(asset["name"] == filename for asset in assets)


def get_target_hardware(asset):

    filename = asset["name"]

    hw_dict = {
    "vision-master-e290.bin": "heltec_e290",
    "vision-master-e290-otp.bin": "heltec_e290_otp",
    "vision-master-e213.bin": "heltec_e213",
    "esp32-loraprs-e22.bin": "esp32-loraprs-e22",
    "esp32-loraprs-ra01.bin": "esp32-loraprs-ra01",
    "heltec_wifi_lora_32_V2.bin": "heltecv2",
    "heltec_wifi_lora_32_V3.bin": "heltecv3",
    "heltec_wifi_lora_32_V4.bin": "heltecv4",
    "heltec_wireless_stick.bin": "heltecstickv3",
    "heltec_wireless_tracker.bin": "heltectracker",
    "wireless-paper.bin": "wirelesspaper",
    "E22-DevKitC.bin": "e22",
    "E22_XML-DevKitC.bin": "e22-XML",
    "E22_1262-DevKitC.bin": "e22-1262",
    "E22_1262_S3-DevKitC-1-N16R8.bin": "e22-1262-s3",
    "E22_1268_S3-DevKitC-1-N16R8.bin": "e22-1268-s3",
    "EoRa-S3-400TB.bin": "ebyte_eora_s3",
    "ttgo_tbeam.bin": "tbeam",
    "ttgo_tbeam_SX1262.bin" : "tbeamSX1262",
    "ttgo_tbeam_SX1268.bin" : "tbeamSX1268",
    "ttgo_tbeam_supreme.bin" : "tbeam_supreme",
    "T-Beam-1W.bin" : "tbeam1w",
    "T-ETH-ELITE_1262.bin" : "t_eth_elite_1262",
    "T3_S3_V13.bin" : "lilygo_t3_s3",
    "t_connect_pro.bin" : "t_connect_pro",
    "ttgo-lora32-v21.bin" : "tlora",
    "t_deck.bin" : "t_deck",
    "t_deck_plus.bin" : "t_deck_plus",
    "t_deck_pro.bin" : "t_deck_pro",
    "wiscore_rak4631.uf2" : "rak4631_uf2",
    "wiscore_rak4631.zip" : "rak4631_zip",
    "heltec_t114.uf2" : "heltec_t114_uf2",
    "heltec_t114.zip" : "heltec_t114_zip",
    "t_echo.uf2" : "t_echo_uf2",
    "t_echo.zip" : "t_echo_zip",
    "faketec_v4.uf2" : "faketecv4_uf2",
    "faketec_v4.zip" : "faketecv4_zip",
    }

    bootloader_dict = {
    "vision-master-e290.bin": "bootloader-s3.bin",
    "vision-master-e290-otp.bin": "bootloader-s3.bin",
    "vision-master-e213.bin": "bootloader-s3.bin",
    "esp32-loraprs-e22.bin": "bootloader.bin",
    "esp32-loraprs-ra01.bin": "bootloader.bin",
    "heltec_wifi_lora_32_V2.bin": "bootloader.bin",
    "heltec_wifi_lora_32_V3.bin": "bootloader-s3.bin",
    "heltec_wifi_lora_32_V4.bin": "bootloader-s3.bin",
    "heltec_wireless_stick.bin": "bootloader-s3.bin",
    "heltec_wireless_tracker.bin": "bootloader-s3.bin",
    "wireless-paper.bin": "bootloader-s3.bin",
    "E22-DevKitC.bin": "bootloader.bin",
    "E22_XML-DevKitC.bin": "bootloader.bin",
    "E22_1262-DevKitC.bin": "bootloader.bin",
    "E22_1262_S3-DevKitC-1-N16R8.bin": "bootloader-s3.bin",
    "E22_1268_S3-DevKitC-1-N16R8.bin": "bootloader-s3.bin",
    "EoRa-S3-400TB.bin": "bootloader-s3-4.bin",
    "ttgo_tbeam.bin": "bootloader.bin",
    "ttgo_tbeam_SX1262.bin" : "bootloader.bin",
    "ttgo_tbeam_SX1268.bin" : "bootloader.bin",
    "ttgo_tbeam_supreme.bin" : "bootloader-s3.bin",
    "T-Beam-1W.bin" : "bootloader-s3.bin",
    "T-ETH-ELITE_1262.bin" : "bootloader-s3-16.bin",
    "T3_S3_V13.bin" : "bootloader-s3-4.bin",
    "t_connect_pro.bin" : "bootloader-s3-16.bin",
    "ttgo-lora32-v21.bin" : "bootloader.bin",
    "t_deck.bin" : "bootloader-s3-16.bin",
    "t_deck_plus.bin" : "bootloader-s3-16.bin",
    "t_deck_pro.bin" : "bootloader-s3-16.bin",
    "wiscore_rak4631.uf2" : "wiscore_rak4631.uf2",
    "wiscore_rak4631.zip" : "wiscore_rak4631.zip",
    "heltec_t114.uf2" : "heltec_t114.uf2",
    "heltec_t114.zip" : "heltec_t114.zip",
    "t_echo.uf2" : "t_echo.uf2",
    "t_echo.zip" : "t_echo.zip",
    "faketec_v4.uf2" : "faketecv4.uf2",
    "faketec_v4.zip" : "faketecv4.zip",
    }

    safeboot_dict = {
    "vision-master-e290.bin": "safeboot-s3.bin",
    "vision-master-e290-otp.bin": "safeboot-s3.bin",
    "vision-master-e213.bin": "safeboot-s3.bin",
    "esp32-loraprs-e22.bin": "safeboot.bin",
    "esp32-loraprs-ra01.bin": "safeboot.bin",
    "heltec_wifi_lora_32_V2.bin": "safeboot.bin",
    "heltec_wifi_lora_32_V3.bin": "safeboot-s3.bin",
    "heltec_wifi_lora_32_V4.bin": "safeboot-s3.bin",
    "heltec_wireless_stick.bin": "safeboot-s3.bin",
    "heltec_wireless_tracker.bin": "safeboot-s3.bin",
    "wireless-paper.bin": "safeboot-s3.bin",
    "E22-DevKitC.bin": "safeboot.bin",
    "E22_XML-DevKitC.bin": "safeboot.bin",
    "E22_1262-DevKitC.bin": "safeboot.bin",
    "E22_1262_S3-DevKitC-1-N16R8.bin": "safeboot-s3.bin",
    "E22_1268_S3-DevKitC-1-N16R8.bin": "safeboot-s3.bin",
    "EoRa-S3-400TB.bin": "safeboot-s3.bin",
    "ttgo_tbeam.bin": "safeboot.bin",
    "ttgo_tbeam_SX1262.bin" : "safeboot.bin",
    "ttgo_tbeam_SX1268.bin" : "safeboot.bin",
    "ttgo_tbeam_supreme.bin" : "safeboot-s3.bin",
    "T-Beam-1W.bin" : "safeboot-s3.bin",
    "T-ETH-ELITE_1262.bin" : "safeboot-s3.bin",
    "T3_S3_V13.bin" : "safeboot-s3.bin",
    "t_connect_pro.bin" : "safeboot-s3.bin",
    "ttgo-lora32-v21.bin" : "safeboot.bin",
    "t_deck.bin" : "safeboot-s3.bin",
    "t_deck_plus.bin" : "safeboot-s3.bin",
    "t_deck_pro.bin" : "safeboot-s3.bin",
    "wiscore_rak4631.uf2" : "wiscore_rak4631.uf2",
    "wiscore_rak4631.zip" : "wiscore_rak4631.zip",
    "heltec_t114.uf2" : "heltec_t114.uf2",
    "heltec_t114.zip" : "heltec_t114.zip",
    "t_echo.uf2" : "t_echo.uf2",
    "t_echo.zip" : "t_echo.zip",
    "faketec_v4.uf2" : "faketecv4.uf2",
    "faketec_v4.zip" : "faketecv4.zip",
    }


    if filename in hw_dict.keys():
        return [hw_dict[filename] , bootloader_dict[filename], safeboot_dict[filename]]
    
    else:
        return [ None, None, None ]


# --- Verification of the ESP32 board folders --------------------------------

# Board folders that hold an nRF52 .uf2/.zip file and no ESP32 images.
NRF_TARGETS = {
    "rak4631_uf2", "rak4631_zip",
    "heltec_t114_uf2", "heltec_t114_zip",
    "t_echo_uf2", "t_echo_zip",
    "faketecv4_uf2", "faketecv4_zip",
}

# Boards built with partitions-16MB-safeboot.csv. They get partitions-16MB.bin
# and bootloader-s3-16.bin (bootloader_dict). A release published before these
# two files gets the shared partitions.bin and bootloader-s3.bin instead, and
# the board is reported with a warning.
BOARDS_16MB_PARTITIONS = {"t_deck", "t_deck_plus", "t_deck_pro", "t_connect_pro", "t_eth_elite_1262"}
PARTITIONS_4MB = "partitions.bin"
PARTITIONS_16MB = "partitions-16MB.bin"
BOOTLOADER_S3 = "bootloader-s3.bin"
BOOTLOADER_S3_16MB = "bootloader-s3-16.bin"

REQUIRED_FILES = ["firmware.bin", "bootloader.bin", "safeboot.bin", "partitions.bin", "otadata.bin"]

# esp_image_header_t: byte 3 high nibble = flash size, bytes 12..13 = chip id
FLASH_SIZE_MB = {0: 1, 1: 2, 2: 4, 3: 8, 4: 16, 5: 32, 6: 64, 7: 128}
CHIP_NAMES = {0x0000: "ESP32", 0x0002: "ESP32-S2", 0x0005: "ESP32-C3",
              0x0009: "ESP32-S3", 0x000C: "ESP32-C2", 0x000D: "ESP32-C6"}

PART_TYPE_APP = 0x00
PART_SUBTYPE_FACTORY = 0x00
PART_SUBTYPE_OTA_0 = 0x10


def chip_name(chip_id):
    return CHIP_NAMES.get(chip_id, "chip 0x%04x" % chip_id)


def read_image_header(path):
    """Chip id and flash size (MB) of an ESP image, or None if it is no ESP image."""
    with open(path, "rb") as f:
        data = f.read(24)
    if len(data) < 24 or data[0] != 0xE9:
        return None
    return {"chip": struct.unpack_from("<H", data, 12)[0],
            "flash_mb": FLASH_SIZE_MB.get(data[3] >> 4)}


def read_partition_table(path):
    """List of (name, type, subtype, offset, size) entries of a partition table."""
    with open(path, "rb") as f:
        data = f.read()
    entries = []
    for pos in range(0, len(data) - 31, 32):
        entry = data[pos:pos + 32]
        if entry[:2] != b"\xaa\x50":
            break
        offset, size = struct.unpack_from("<II", entry, 4)
        name = entry[12:28].split(b"\0")[0].decode(errors="replace")
        entries.append((name, entry[2], entry[3], offset, size))
    return entries


def verify_board(board_dir):
    """Check that the files of one ESP32 board folder fit together.
    Returns (errors, warnings), two lists of messages."""
    board_dir = Path(board_dir)
    errors = []
    warnings = []

    for name in REQUIRED_FILES:
        if not (board_dir / name).is_file():
            errors.append(name + " is missing")
    if errors:
        return errors, warnings

    app = read_image_header(board_dir / "firmware.bin")
    if app is None:
        return ["firmware.bin is no ESP image"], warnings
    if app["flash_mb"] is None:
        return ["firmware.bin declares an unknown flash size"], warnings

    for name in ("bootloader.bin", "safeboot.bin"):
        hdr = read_image_header(board_dir / name)
        if name == "bootloader.bin":
            boot_flash_mb = hdr["flash_mb"] if hdr else None
        if hdr is None:
            errors.append(name + " is no ESP image")
        elif hdr["chip"] != app["chip"]:
            errors.append("%s is built for %s, firmware.bin for %s"
                          % (name, chip_name(hdr["chip"]), chip_name(app["chip"])))
        elif name == "bootloader.bin" and (hdr["flash_mb"] is None or hdr["flash_mb"] > app["flash_mb"]):
            errors.append("bootloader.bin declares %s MB flash, the board has %d MB"
                          % (hdr["flash_mb"], app["flash_mb"]))

    parts = read_partition_table(board_dir / "partitions.bin")
    if not parts:
        errors.append("partitions.bin is no valid partition table")
        return errors, warnings

    flash_bytes = app["flash_mb"] * 1024 * 1024
    table_end = max(offset + size for (_, _, _, offset, size) in parts)
    if table_end > flash_bytes:
        errors.append("partitions.bin ends at %d KB, the board has %d MB flash"
                      % (table_end // 1024, app["flash_mb"]))
    elif boot_flash_mb is not None and table_end > boot_flash_mb * 1024 * 1024:
        errors.append("partitions.bin ends at %d KB, bootloader.bin declares %d MB flash"
                      % (table_end // 1024, boot_flash_mb))

    for image, subtype, label in (("firmware.bin", PART_SUBTYPE_OTA_0, "app (ota_0)"),
                                  ("safeboot.bin", PART_SUBTYPE_FACTORY, "safeboot (factory)")):
        slot = [p for p in parts if p[1] == PART_TYPE_APP and p[2] == subtype]
        image_size = (board_dir / image).stat().st_size
        if not slot:
            errors.append("partitions.bin has no %s partition" % label)
        elif image_size > slot[0][4]:
            errors.append("%s is %d KB, the %s partition only %d KB"
                          % (image, image_size // 1024, label, slot[0][4] // 1024))

    if board_dir.name in BOARDS_16MB_PARTITIONS and table_end <= 4 * 1024 * 1024:
        warnings.append("built with the 16 MB partition layout, gets the shared 4 MB partitions.bin"
                        " (release has no " + PARTITIONS_16MB + ")")

    return errors, warnings


def report_board(label, errors, warnings):
    if errors:
        print("ERROR  " + label)
    elif warnings:
        print("WARN   " + label)
    else:
        print("OK     " + label)
    for msg in errors:
        print("         error: " + msg)
    for msg in warnings:
        print("         warning: " + msg)


def check_tree(root):
    """--check: verify every ESP32 board folder below root, change nothing."""
    root = Path(root)
    board_dirs = sorted(p.parent for p in root.rglob("firmware.bin")
                        if p.parent.name not in NRF_TARGETS and "invalid" not in p.relative_to(root).parts)
    if not board_dirs:
        print("no board folders found below " + str(root))
        return 1
    failed = 0
    for board_dir in board_dirs:
        errors, warnings = verify_board(board_dir)
        report_board(board_dir.relative_to(root).as_posix(), errors, warnings)
        if errors:
            failed += 1
    print("---------------------------")
    print("%d board folders checked, %d failed" % (len(board_dirs), failed))
    return 1 if failed else 0


# Progress of the download run; the Ctrl-C handler prints its summary from it.
progress = {"release": None, "failed_boards": []}


def print_failed_boards(failed_boards):
    print("%d board folders failed the check and were moved to %s:"
          % (len(failed_boards), storage_dir + "/meshcom_fw/invalid"))
    for board in failed_boards:
        print("  " + board)


def download_releases():
    """Download all releases and verify every ESP32 board; returns the exit code."""
    print("MeshCom Releases Downloader")
    meshcom_fw_path = storage_dir + "/meshcom_fw"
    meshcom_release_path = meshcom_fw_path + "/release"
    meshcom_prerelease_path = meshcom_fw_path + "/prerelease"
    meshcom_invalid_path = meshcom_fw_path + "/invalid"
    failed_boards = progress["failed_boards"]


    Path(meshcom_release_path).mkdir(parents=True, exist_ok=True)
    Path(meshcom_prerelease_path).mkdir(parents=True, exist_ok=True)

    releases = get_releases()

    for release in releases:
        print("---------------------------")
        tagname = release['tag_name']
        print(tagname)
        progress["release"] = tagname
        if release["prerelease"]:
            target_path = meshcom_prerelease_path + "/" + tagname + "/"
        else:
            target_path = meshcom_release_path + "/" + tagname + "/"
        esp32_board_dirs = []

        for asset in release['assets']:
            [target_hw , target_bootloader, target_safeboot] = get_target_hardware(asset)
            filename = asset["name"]
            asset_url = asset["browser_download_url"]
            
            if target_hw is not None:
                target_asset_path = target_path + target_hw + "/"

                Path(target_asset_path).mkdir(parents=True, exist_ok=True)

                if target_hw in NRF_TARGETS:
                    target_filename = target_asset_path + target_bootloader
                else:
                    target_filename = target_asset_path + "firmware.bin"
                if os.path.isfile(target_filename):
                    print(tagname + " - " + filename +  " already exists -> skipping")
                else:
                    print(tagname + " - " + filename +  " downloading")
                    fetch(asset_url, target_filename)

                if target_hw not in NRF_TARGETS:
                    # Download corresponding bootloader + safeboot + partitions + otadata.
                    # A 16 MB board gets partitions-16MB.bin and bootloader-s3-16.bin; a release
                    # published before them has neither, the board then gets the 4 MB/8 MB pair
                    # (verify_board warns).
                    target_partitions = PARTITIONS_4MB
                    if target_hw in BOARDS_16MB_PARTITIONS:
                        if has_asset(release['assets'], PARTITIONS_16MB) and has_asset(release['assets'], BOOTLOADER_S3_16MB):
                            target_partitions = PARTITIONS_16MB
                        else:
                            target_bootloader = BOOTLOADER_S3
                    download_asset(release['assets'],target_bootloader,target_asset_path + "bootloader.bin")
                    download_asset(release['assets'],target_safeboot,target_asset_path + "safeboot.bin")
                    download_asset(release['assets'],target_partitions,target_asset_path + "partitions.bin")
                    download_asset(release['assets'],"otadata.bin",target_asset_path + "otadata.bin")
                    esp32_board_dirs.append((target_hw, target_asset_path))

        # Verify every ESP32 board of this release, also folders downloaded by
        # an earlier run, and keep a broken one away from the online flasher.
        print("")
        print("DOWNLOAD REPORT:")
        for target_hw, board_dir in esp32_board_dirs:
            errors, warnings = verify_board(board_dir)
            report_board(tagname + "/" + target_hw, errors, warnings)
            if errors:
                invalid_dir = Path(meshcom_invalid_path) / tagname / target_hw
                if invalid_dir.exists():
                    shutil.rmtree(invalid_dir)
                invalid_dir.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(str(Path(board_dir)), str(invalid_dir))
                print("         moved to " + invalid_dir.as_posix())
                failed_boards.append(tagname + "/" + target_hw)
        progress["release"] = None

    print("---------------------------")
    if failed_boards:
        print_failed_boards(failed_boards)
        return 1
    print("all ESP32 board folders passed the check")
    return 0


def main():
    parser = argparse.ArgumentParser(description="Download the MeshCom release assets for the online flasher and verify that the files of every board fit together.")
    parser.add_argument("--check", nargs="?", const=storage_dir + "/meshcom_fw", metavar="PATH",
                        help="only verify the board folders below PATH (default ./meshcom_fw), download and move nothing")
    args = parser.parse_args()

    if args.check is not None:
        return check_tree(args.check)
    return download_releases()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        # Ctrl-C: no traceback; fetch() has already removed a partial download.
        # The release in progress is not checked, its files are incomplete.
        print("")
        print("aborted by user (Ctrl-C)")
        if progress["release"]:
            print("release %s was not completed and not checked, the next run continues it"
                  % progress["release"])
        if progress["failed_boards"]:
            print_failed_boards(progress["failed_boards"])
        sys.exit(130)
