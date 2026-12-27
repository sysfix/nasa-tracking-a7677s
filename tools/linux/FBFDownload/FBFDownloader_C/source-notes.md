# FBFDownloader_C source notes

English translation of `源码说明.txt`. The original Chinese file is kept because other documents may refer to that filename.

## Cross-compile method

Example using the buildroot-gcc463 cross-compile toolchain:

The gcc binary path is:

```
/home/toolchain/buildroot-gcc463/usr/bin/mipsel-linux-gcc
```

```
export CROSS=/home/toolchain/buildroot-gcc463/usr/bin/mipsel-linux-
cd <source directory>
make -f FBFDownloader_makefile_cross
```

For some toolchains you also need:

```
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/toolchain/buildroot-gcc463/usr/lib
```

The generated `fbfdownloader_cross` is the download tool.

## Program flow

The program entry is `FBFDownloader.c:728 main(int argc, char *argv[])`.

`FBFDownloader.c:732 ParseCommandLine` parses arguments, including:

- `-b BinFile.bin` (required)
- `-p logFilePath` (optional; directory for logs and temporary files generated during download)

`FBFDownloader.c:780 PInstanceParams lpInstanceParam`. This structure stores download-related parameters.

`FBFDownloader.c:790-800` extracts download-related parameters from `BinFile.bin`.

`FBFDownloader.c:813` runs the download function `InitializeBL(lpInstanceParam)`.

- `WtptpDownLoad.c:6 InitializeBL(PInstanceParams pInstParam)`
- `WtptpDownloader.c:2762 BOOL WtptpDownLoad_InitializeBL(struct CWtptpDownLoad *me,PInstanceParams pInstParam)`
- `WtptpDownloader.c:2867-2892` parameter parsing and preparation before download
- `WtptpDownloader.c:2901` creates the device-detect thread that watches download-port enumeration
- `WtptpDownloader.c:535 PVOID WtptpDownLoad_WtptpDeviceDetectThread(PVOID Arg)`
- `WtptpDownloader.c:541 WtptpDownLoad_init_hotplug_sock` creates a socket used to detect download-device hotplug
- `WtptpDownloader.c:542 BulkDevNonDrv_FindAllSupportedDevices` detects already attached download devices and decides whether a device is a download device from its PID and VID
- `WtptpDownloader.c:554` if a download device is already present, open it with `WtptpDownLoad_WtptpOpenDevice`
- `WtptpDownloader.c:581 BulkDevNonDrv_CheckDevForNetLink` detects download-device plug/unplug events
  - `WtptpDownloader.c:590` device inserted: open the device with `WtptpDownLoad_WtptpOpenDevice`
  - `WtptpDownloader.c:610` device removed: stop the download flow with `WtptpDownLoad_SetAndWaitForThreadExit`

## Opening the device

`WtptpDownloader.c:482 void WtptpDownLoad_WtptpOpenDevice(struct CWtptpDownLoad *me,struct CWtptpDownLoad *pWtptpDownLoad, USB_HANDLE *pLinuxUsb)`

- `WtptpDownloader.c:492-507` preparation: create a log file from the device path
- `WtptpDownloader.c:509` open-device function `WtptpDownLoad_OpenDevice`

`WtptpDownloader.c:916 BOOL WtptpDownLoad_OpenDevice(struct CWtptpDownLoad *me,PDEVICE pDev)`

- `WtptpDownloader.c:954 WtptpDownLoad_GetDeviceBootType` gets the device model and type (`BootRom`, `BootLoader`)
  - Main flow of this step:
    1. Open the USB port: `WtptpDownloader.c:725 OpenUsbPort`
    2. Handshake with the chip and send the Preamble message: `WtptpDownloader.c:736 SendPreamble`
    3. Get the chip's current state: `WtptpDownloader.c:747 GetTargetMessage`
    4. Send the GetVersion message to get the chip model and type: `WtptpDownloader.c:764 GetVersion`
    5. Process the GetVersion response: `WtptpDownloader.c:769-912`
- If the device type is `BootRom`, the module is a blank board, so a BootRom download thread is created. `WtptpDownloader.c:971-988`
  - BootRom download (blank-board download, ForceDownload) downloads OBM into module DDR. After that download finishes, the current BootROM device is removed automatically. The module then attaches to the host as BootLoader. The tool detects the device again, and its type is BootLoader.
- If the device type is `BootLoader`, the board is not blank, so a BootLoader download thread is created. `WtptpDownloader.c:989-1010`

BootRom and BootLoader download are similar: both download by calling `WtptpDownLoad_WTPTPDownLoad`. The main difference is that after BootLoader download finishes, the download state is set to `kProcCompleted` (success, `WtptpDownloader.c:251`) or `kProcAborting` (failure, `WtptpDownloader.c:258`), and then the tool exits. After BootRom download finishes, the tool does not exit; the device-detect thread keeps running.

## Core download function

The core download function flow is:

`WtptpDownloader.c:2044 BOOL WtptpDownLoad_WTPTPDownLoad(struct CWtptpDownLoad *me,PDEVICE pDev)`

- `WtptpDownloader.c:2049-2141` sets download-related parameters and the Image List, and computes the total download size
- `WtptpDownloader.c:2143-2561` downloads and programs each image
  - `WtptpDownloader.c:2153 WtptpDownLoad_DownloadImage`
  - `WtptpDownloader.c:1019 BOOL WtptpDownLoad_DownloadImage(struct CWtptpDownLoad *me,PDEVICE pdev, int iFile,const t_ImageFileList* plImgFileList, UINT64 uiAllimgsize,UINT64 *uidownloadsize,int nImages,char* strDownloadImgName)`
  - This function downloads the image into module DDR. Approximate flow:
    1. SendPreamble
    2. GetVersion
    3. These two steps are skipped for the first image, because `WtptpDownLoad_GetDeviceBootType` already ran them
    4. SelectImage `WtptpDownloader.c:1103`
    5. VerifyImage `WtptpDownloader.c:1117`
    6. GetBadBlockInfo `WtptpDownloader.c:1188`
    7. DataHeader
    8. Data (transfer all image data through Data)
    9. Done `WtptpDownloader.c:1447`
  - `WtptpDownloader.c:2160-2552` after the image is downloaded to DDR, the module starts programming the image to flash. This code mainly uses `GetWtpMessage` to get the module programming status
  - `WtptpDownloader.c:2512` when the tool receives a message that the module is in PlatformReady state, image programming is complete

After all images have been downloaded and programmed, if CRC checking is enabled in the blf (supported on some platforms), the module computes the CRC of the programmed images and reports it to the tool. `WtptpDownloader.c:2565-2596`

## Other notes

The image mentioned in the download process above is not the `BinFile.bin` file. `BinFile.bin` is a package file that includes download parameters, download images, and related content. During download it is parsed by the class in `BinFileWtp.h` (a C++ class ported to a C-style class).
