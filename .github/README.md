# Linux for the Lumia 950 XL (cityman), branch `lineage-24-cityman`

Mainline-based kernel used for LineageOS 24 (Android 17) on the Microsoft
Lumia 950 XL, MSM8994. It is a fork of
[msm8994-mainline/linux](https://github.com/msm8994-mainline/linux), branch
`perf` at `e430d991703` (Linux 7.3-rc2 plus 407 commits), with a few commits
for the Lumia on top. The kernel documentation is in [README](../README).

Work in progress: it runs on the phone from RAM with a test ramdisk (display,
USB, eMMC, eight cores, Bluetooth controller, Wi-Fi interface up). Android has
not booted on it yet.

## Changes of this branch

| Commit | Change | Where it comes from |
|---|---|---|
| `5eeebd1b344` | ramoops layout of the 3.10 kernel | layout of the Android4Lumia950 3.10 kernel |
| `b49d79aeb63` | CAMSS selects `VIDEOBUF2_VMALLOC` | build fix |
| `72831be739f` | USB high-speed PHY setup on the octagon boards | PHY support and node layout of davigamer987's OnePlus 2, tuning values of the Lumia 3.10 device tree |
| `344ffffeb32` | QCA6174A Wi-Fi on PCIe1 | slot and power sequencing of davigamer987's OnePlus 2, wiring from the Lumia 3.10 device tree |
| `d71e08b5516` | pulse of the PCIe core reset | found by EpicLPer (Stefan Kern) in [`octagon-next`](https://github.com/EpicLPer/linux/tree/octagon-next) (`7bedb9e31385`, `003190c3e356`), from the ACPI tables of the phone |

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
- **EpicLPer** (Stefan Kern): IPA v2 driver and BAM DMA changes in this base,
  and `octagon-next`, the reference for Wi-Fi on the Lumia.
- **Konrad Dybcio** and **Gustave Monce**: MSM8994 and Lumia 950/950 XL support
  in mainline Linux, with Krzysztof Kozlowski, Petr Vorel, Dang Huynh and the
  other contributors of those device trees.
- **WOA-Project** (imbushuo, Gustave Monce, Googulator and contributors):
  [Lumia950XLPkg](https://github.com/WOA-Project/Lumia950XLPkg) and its ACPI
  tables, and [Ice5Lp2k](https://github.com/WOA-Project/Ice5Lp2k), the driver
  the UC120 one is based on.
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
