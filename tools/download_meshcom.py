import urllib.request
import json
from pathlib import Path
import os.path

storage_dir = "."



release_url = 'https://api.github.com/repos/icssw-org/MeshCom-Firmware/releases'

def get_releases():
    with urllib.request.urlopen(release_url) as response:
        return json.loads(response.read())
    
def download_asset(assets,filename,target_filename):
    for asset in assets:
        if asset["name"] == filename:
            asset_url = asset["browser_download_url"]
            if os.path.isfile(target_filename):
                    print(target_filename +  " already exists -> skipping")
            else:
                    print(target_filename +  " downloading")
                    urllib.request.urlretrieve(asset_url, target_filename)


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
    "EoRa-S3-400TB.bin": "eora-s3-400tb",
    "ttgo_tbeam.bin": "tbeam",
    "ttgo_tbeam_SX1262.bin" : "tbeamSX1262",
    "ttgo_tbeam_SX1268.bin" : "tbeamSX1268",
    "ttgo_tbeam_supreme.bin" : "tbeam_supreme",
    "T-Beam-1W.bin" : "tbeam1w",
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
    "faketec_v4.uf2" : "faketec_v4_uf2",
    "faketec_v4.zip" : "faketec_v4_zip",
    }

    bootloader_dict = {
    "vision-master-e290.bin": "bootloader-s3.bin",
    "vision-master-e290-otp.bin": "bootloader-s3.bin",
    "vision-master-e213.bin": "bootloader-s3.bin",
    "esp32-loraprs-e22.bin": "bootloader-s3.bin",
    "esp32-loraprs-ra01.bin": "bootloader-s3.bin",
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
    "EoRa-S3-400TB.bin": "bootloader-s3.bin",
    "ttgo_tbeam.bin": "bootloader.bin",
    "ttgo_tbeam_SX1262.bin" : "bootloader.bin",
    "ttgo_tbeam_SX1268.bin" : "bootloader.bin",
    "ttgo_tbeam_supreme.bin" : "bootloader-s3.bin",
    "T-Beam-1W.bin" : "bootloader-s3.bin",
    "T3_S3_V13.bin" : "bootloader-s3-4.bin",
    "t_connect_pro.bin" : "bootloader-s3.bin",
    "ttgo-lora32-v21.bin" : "bootloader.bin",
    "t_deck.bin" : "bootloader-s3.bin",
    "t_deck_plus.bin" : "bootloader-s3.bin",
    "t_deck_pro.bin" : "bootloader-s3-16.bin",
    "wiscore_rak4631.uf2" : "wiscore_rak4631.uf2",
    "wiscore_rak4631.zip" : "wiscore_rak4631.zip",
    "heltec_t114.uf2" : "heltec_t114.uf2",
    "heltec_t114.zip" : "heltec_t114.zip",
    "t_echo.uf2" : "t_echo.uf2",
    "t_echo.zip" : "t_echo.zip",
    "faketec_v4.uf2" : "faketec_v4.uf2",
    "faketec_v4.zip" : "faketec_v4.zip",
    }

    safeboot_dict = {
    "vision-master-e290.bin": "safeboot-s3.bin",
    "vision-master-e290-otp.bin": "safeboot-s3.bin",
    "vision-master-e213.bin": "safeboot-s3.bin",
    "esp32-loraprs-e22.bin": "safeboot-s3.bin",
    "esp32-loraprs-ra01.bin": "safeboot-s3.bin",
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
    "faketec_v4.uf2" : "faketec_v4.uf2",
    "faketec_v4.zip" : "faketec_v4.zip",
    }


    if filename in hw_dict.keys():
        return [hw_dict[filename] , bootloader_dict[filename], safeboot_dict[filename]]
    
    else:
        return [ None, None, None ]



if __name__ == "__main__":
    print("MeshCom Releases Downloader")
    meshcom_fw_path = storage_dir + "/meshcom_fw"
    meshcom_release_path = meshcom_fw_path + "/release"
    meshcom_prerelease_path = meshcom_fw_path + "/prerelease"


    Path(meshcom_release_path).mkdir(parents=True, exist_ok=True)
    Path(meshcom_prerelease_path).mkdir(parents=True, exist_ok=True)

    releases = get_releases()

    for release in releases:
        print("---------------------------")
        tagname = release['tag_name']
        print(tagname)
        if release["prerelease"]:
            target_path = meshcom_prerelease_path + "/" + tagname + "/"
        else:
            target_path = meshcom_release_path + "/" + tagname + "/"

        for asset in release['assets']:
            [target_hw , target_bootloader, target_safeboot] = get_target_hardware(asset)
            filename = asset["name"]
            asset_url = asset["browser_download_url"]
            
            if target_hw is not None:
                target_asset_path = target_path + target_hw + "/"

                Path(target_asset_path).mkdir(parents=True, exist_ok=True)

                if target_hw == "rak4631_uf2" or target_hw == "rak4631_zip" or target_hw == "heltec_t114_uf2" or target_hw == "heltec_t114_zip"  or target_hw == "t_echo_uf2" or target_hw == "t_echo_zip" or target_hw == "faketec_v4_uf2" or target_hw == "faketec_v4_zip":
                    target_filename = target_asset_path + target_bootloader
                else:
                    target_filename = target_asset_path + "firmware.bin"
                if os.path.isfile(target_filename):
                    print(tagname + " - " + filename +  " already exists -> skipping")
                else:
                    print(tagname + " - " + filename +  " downloading")
                    urllib.request.urlretrieve(asset_url, target_filename)

                if target_hw != "rak4631_uf2" and target_hw != "rak4631_zip" and target_hw != "heltec_t114_uf2" and target_hw != "heltec_t114_zip"  and target_hw != "t_echo_uf2" and target_hw != "t_echo_zip" and target_hw != "faketec_v4_uf2" and target_hw != "faketec_v4_zip":
                    # Download corresponding bootloader + safeboot + partitions + otadata
                    download_asset(release['assets'],target_bootloader,target_asset_path + "bootloader.bin")
                    download_asset(release['assets'],target_safeboot,target_asset_path + "safeboot.bin")
                    download_asset(release['assets'],"partitions.bin",target_asset_path + "partitions.bin")
                    download_asset(release['assets'],"otadata.bin",target_asset_path + "otadata.bin")