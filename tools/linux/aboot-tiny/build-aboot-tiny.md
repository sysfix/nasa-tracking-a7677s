# Build aboot-tiny (customer example)

English translation of `编译aboot-tiny说明(客户实例).txt`. The original Chinese file is kept.

Customer example, for reference only.

## Step 1

Download `fsl-imx-x11-glibc-x86_64-meta-toolchain-qte-cortexa7hf-vfp-neon-toolchain-qte-3.14.52-1.1.0.sh`.

## Step 2

Install with root privileges and extract to the `/opt` directory.

## Step 3

Configure the `PATH` environment. This can be skipped for the toolchain from step 1 (poky).

Edit `/etc/profile` with `vi /etc/profile`, and append this command at the end of the file:

```
export PATH=/opt/gcc-linaro-7.5.0-2019.12-i686_arm-linux-gnueabihf/bin:$PATH
```

## Step 4

Set up the toolchain. For the current toolchain (poky), this is generally required:

```
source /opt/fsl-imx-x11/3.14.52-1.1.0/environment-setup-cortexa7hf-vfp-neon-poky-linux-gnueabi
export CFLAGS="-march=armv7-a -mfloat-abi=hard -mfpu=neon -mtune=cortex-a7 --sysroot=/opt/fsl-imx-x11/3.14.52-1.1.0/sysroots/cortexa7hf-vfp-neon-poky-linux-gnueabi/"
export LDFLAGS="-march=armv7-a -mfloat-abi=hard -mfpu=neon -mtune=cortex-a7 --sysroot=/opt/fsl-imx-x11/3.14.52-1.1.0/sysroots/cortexa7hf-vfp-neon-poky-linux-gnueabi/"
```

## Step 5

Verify that the compile tools installed successfully:

```
arm-poky-linux-gnueabi-gcc  -v
```

## Step 6

Build. Enter the build directory. The path below is relative:

```
cd aboot-tiny/apps/aboot-tiny
make -j 16 CONTIKI_VERSION_OVERRIDE=2021.01.08-9-ge7f964a3f CROSS_COMPILE_PREFIX=arm-poky-linux-gnueabi- HOST_OS=Linux
```

For an Android build, use the Android toolchain, for example:

```
make -j 16 CONTIKI_VERSION_OVERRIDE=2021.01.08-9-ge7f964a3f CROSS_COMPILE_PREFIX=arm-linux-androideabi- CC=armv7a-linux-androideabi16-clang LD_OVERRIDE=armv7a-linux-androideabi16-clang HOST_OS=Android
```
