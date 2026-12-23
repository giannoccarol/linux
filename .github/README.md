# Linux for the Lumia 950 XL (cityman), branch `lineage-24-cityman`

Mainline-based kernel used for LineageOS 24 (Android 17) on the Microsoft
Lumia 950 XL, MSM8994. It is a fork of
[msm8994-mainline/linux](https://github.com/msm8994-mainline/linux), branch
`perf` (Linux 7.3-rc2), with the commits for the Lumia on top. The kernel
documentation is in [README](../README).

Work in progress: Android boots on it with display, touch, GPU, Wi-Fi, CPU
scaling, audio, sensors, vibration, charging, hardware video decoding and
encoding, double tap to wake, NFC, the microSD card and the two cameras. The
modem starts and the GPS gets a fix. System suspend works and the Wi-Fi stays
connected meanwhile. It needs `CONFIG_PCIEPORTBUS=y`: without the port driver
the resume hangs on the PCIe controller. The Type-C port can be a USB host and
has the DisplayPort alternate mode: the picture reaches the bridge, no dock or
monitor tried yet. The iris camera is missing.

## Changes of this branch

Hardware values (voltages, currents, timings, GPIOs) come from the 3.10 kernel of
the Lumia and its device tree unless a line says otherwise.

| Area | Commits | Change | Where it comes from |
|---|---|---|---|
| Logs, watchdog, restart | `5eeebd1b344` `33411177729` `90b529d3478` `20e569d4d7d` `5ef2318798e` | ramoops where the 3.10 kernel looks for it, watchdog on from the start and off in suspend, restart reason for the LK | layout of the Android4Lumia950 kernel |
| USB | `72831be739f` `1c321c1d8d5` `0f01d29e44f` | high-speed PHY setup, no LPM as a gadget, block held in reset in suspend | PHY support and node layout of davigamer987's OnePlus 2 |
| Wi-Fi | `344ffffeb32` `d71e08b5516` `e3d9c1d6cad` | QCA6174A on PCIe1, pulse of the PCIe core reset, address of the phone given by userspace | sequencing of davigamer987's OnePlus 2; the reset was found by EpicLPer (Stefan Kern) in [`octagon-next`](https://github.com/EpicLPer/linux/tree/octagon-next) (`7bedb9e31385`, `003190c3e356`), from the ACPI tables of the phone |
| CPU and GPU | `3adce9717b4` `93bb09ad66a` `a678c65665e` `694919f702d` `7ded1b5ad72` `66c0c898f95` `d118ba90edf` | frequencies per speed bin, idle states, power figures, GPU levels, interconnect of the clusters | CPR, cpufreq, CCI and cold rail drivers of davigamer987 |
| Cost of a CPU frequency change | `69731e9d66f` `659f0059a8a` `2bdd6ef37e8` | requests to the RPM only when a bandwidth changes, bandwidth of the CPUs voted only while awake, `down_rate_limit_us` in schedutil | the vote while awake is the one of the 3.10 kernel; the name and the idea of the limit are those of the schedutil of the Android kernels (Steve Muckle, Linaro and Google) |
| Supply of the multimedia blocks | `7d8a94c1aa5` | VDD_CX voted with the clocks of the display, cameras and video codec | levels of the 3.10 clock driver |
| Audio | `67f4bbc7900` `8ea4247c0a8` `2c7a766fd07` `8ae49051577` | ADSP power, WCD9330 with its microphones, audio pool | codec and machine drivers of davigamer987 and Android4Lumia950 |
| Charging and battery | `38b650e9c3d` `7a2a1d09381` `73ba4fc798c` | USB-C current from the UC120, temperature limits, battery gauge ready in 0.25 s instead of 20 | UC120, charger and gauge drivers of Android4Lumia950 |
| Display | `ddb3f7bc8a3` `d0d32bd1f8c` `4c0864582cc` `e3e207fb196` `8cc57f7bedd` `2810c369427` `d06f66859e3` | brightness range, link speed, end of a frame, low power mode for the always-on display, 50 ms less to switch the display on | panel driver of sonic011gamer |
| Sensors and vibration | `22f29935a1c` `dcc0949ee42` | power of the sensors, drive and brake of the motor | haptics driver of davigamer987 |
| NFC | `1032dec49b8` `50d38a11948` | `/dev/pn54x` for the PN547 | the interface is the one of the NXP `nq-nci` and `pn54x` drivers |
| Touch | `8e4509753b9` `19fb7faa288` `a297474acb9` `cb4569bcf92` `6f93c1c1c8f` `4c9fa11cc4e` `5c6890640fe` | double tap to wake, also with the always-on display; wakeup threshold of the 3.10 kernel, time between the taps settable from the device tree; no reset of the controller when the screen comes on, which lost the first touches | gesture support of davigamer987 |
| Modem, video codec | `1ee1aa27b13` `9b1fdd28447` `f75ab863513` | device tree nodes, H.264 encoder without long-term frames | drivers of davigamer987 and EpicLPer |
| Temperatures | `0f1987d03f3` | board thermistors and limits | thresholds of the 3.10 build |
| Camera flash | `4138a99624c` `ea9df5ebe24` | driver of the rear flash, used as a torch so far | registers from the 3.10 driver of hraj9258 |
| Wi-Fi in suspend | `59ce65e2285` `68c13d5438f` `d460c171f63` `1dcdd0bc62b` `13be794738a` | no monitor interface for multicast frames, which made the firmware refuse to suspend; ARP and NS answered by the chip; wake up on traffic for the phone | the ARP and NS offload follows the one of ath11k |
| USB host | `33ec2b7e847` `5ad7436d91d` `b4c542ccf3b` `aca5453a5df` `ff835953044` | 5 V boost of the PMI8994, OTG of the charger, VBUS and PHY for the role, source role of the UC120 | charger and UC120 drivers of Android4Lumia950 |
| Video out | `376805decc2` `3a34af91d7d` `d81935be8b9` `8cf579126ad` `2cc55b4bd29` `a095171e8df` | HDMI PHY of MSM8994, the ANX7816/7818 behind the Type-C port, USB Power Delivery with the DisplayPort alternate mode in the UC120 driver, lane switch | PHY sequences of the Qualcomm 3.10 kernel; order of the link training, video and audio from the SlimPort driver of Analogix in the kernel of the LG G4 ([android_kernel_lge_msm8992](https://github.com/LineageOS/android_kernel_lge_msm8992), `d25caae7761f`); registers and roles of the UC120 from the WOA-Project drivers below; the USB PD part follows the one we wrote for the 3.10 kernel |
| Cameras | `da012c087ae` `b93d79b5b52` `ad68a5f28ce` `037ab3fe104` `3b9f0e0a8e0` `9c45823c5ad` `5d1d212340c` `5eb1cf52729` `4619a42fdbc` | drivers of the IMX230, the VS6955 and the lens; CPP buffers in one mapping; raw frames next to the processed ones; settings of the image processor applied to the image they are for | CAMSS, image processor and CPP drivers of davigamer987; register tables of the IMX230 and lens protocol from the 3.10 work of hraj9258, with Rohm's `bu63165.c` as a model |
| Build | `b49d79aeb63` | CAMSS selects `VIDEOBUF2_VMALLOC` | |

## Credits

Almost everything here is the work of others. The commits keep their authors.

- **davigamer987** (`dvg987`), [msm8994-mainline](https://github.com/msm8994-mainline):
  the base of this branch and most of what it adds to mainline: clocks, power
  domains, CPR and cpufreq, PCIe, USB, SMMU, display and Adreno 430 fixes,
  Venus, CAMSS and camera sensors, audio codecs, modem voice calls, haptics,
  flash LEDs, thermal, and the OnePlus 2 device tree.
- **sonic011gamer** and [Android4Lumia950](https://github.com/Android4Lumia950/linux):
  the MSM8994 and Lumia octagon bring-up this base includes: interconnect,
  20 nm DSI PHY, dual DSI display and AMS567DJ06 panel driver, Adreno 430,
  WCD9330 and TAS2552/2553 audio, ADSP, PMI8994 charger and fuel gauge, UC120
  Type-C driver, and the Lumia 950 and 950 XL device trees. djokcho, EpicLPer,
  j0sh1x and the community for the 3.10 port the hardware values come from.
- **hraj9258**: the rear flash, the IMX230 and its lens on the 3.10 kernel of the
  Lumia 950 and 950 XL.
- **NXP**: the interface of the PN54x character device.
- **EpicLPer** (Stefan Kern): IPA v2 driver and BAM DMA changes in this base,
  and `octagon-next`, the reference for Wi-Fi on the Lumia.
- **Konrad Dybcio** and **Gustave Monce**: MSM8994 and Lumia 950/950 XL support
  in mainline Linux, with Krzysztof Kozlowski, Petr Vorel, Dang Huynh and the
  other contributors of those device trees.
- **WOA-Project** (imbushuo, Gustave Monce, Googulator and contributors):
  [Lumia950XLPkg](https://github.com/WOA-Project/Lumia950XLPkg) and its ACPI
  tables, [Ice5Lp2k](https://github.com/WOA-Project/Ice5Lp2k), the driver the
  UC120 one is based on, and [LumiaUSBC](https://github.com/WOA-Project/LumiaUSBC)
  (Googulator), where the start of the FPGA and the GPIOs of the lane switch come
  from. LumiaWoA's TypeCMux for the same switch.
- **Analogix** and **LG**: the SlimPort driver for the ANX7816, reference for the
  bridge. **Enric Balletbo i Serra**, Google and Analogix: the `anx78xx` bridge
  driver it is written on.
- **Dmitry Baryshkov**: Qualcomm SMMU v1 and MSM IOMMU series.
- **Stephan Gerhold** and **Vincent Knecht** (msm8916-mainline): q6voice.
- **Yassine Oudjana** and **Alejandro Tafalla**: SMBCHG charger driver.
- **Brian Masney** and **Linaro**: the MSM8974 interconnect driver the MSM8994
  one is based on.
- **Jie Zhang**: drm/msm scheduler priority fix. **Isaac J. Manjarres** and
  **Lee Jones** (Android Common Kernel): ashmem shim and USB gadget uevents.
- **LineageOS** ([kernel configs](https://github.com/LineageOS/android_kernel_mainline_configs))
  and the **Android Open Source Project**: the configuration fragments used for
  the Android build.
- **lk2nd** ([msm8916-mainline](https://github.com/msm8916-mainline/lk2nd),
  Stephan Gerhold and contributors) and its Android4Lumia950 fork: the
  bootloader that starts this kernel.
- **Linus Torvalds** and all the contributors of the Linux kernel.

If your work is here and your name is not, tell me and I will add it.
