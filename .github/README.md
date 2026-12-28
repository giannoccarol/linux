# Linux for the Lumia 950 (talkman), branch `lineage-24-talkman`

Mainline-based kernel for LineageOS 24 (Android 17) on the Microsoft Lumia 950,
MSM8992: the branch of the Lumia 950 XL, described below, with the smaller chip and
the board of the 950 on top. **Android runs with it on a Lumia 950 (RM-1104) since
26 December 2026**: six cores with their voltages, storage, display, touch, GPU, Wi-Fi,
Bluetooth, modem, audio processor, hardware video, sensors, vibration, sleep and both cameras
through the image engine, 4G, mobile data, calls with a SIM and the GPS outdoors. Wireless charging stops after a
few seconds on one pad and stays on with another. One thing does not work as it should on that phone: NFC sees a card
and loses it, and the back cover, which carries the coil, has still to be ruled out. Not tried yet: a real monitor or
dock.
The builds are in the
[releases](https://github.com/giannoccarol/android_device_msft_talkman_mainline/releases).
Voltages, clocks and limits are the ones that the 3.10 kernel has on the same phone.

| Area | Commits | Change | Where it comes from |
|---|---|---|---|
| Temperatures | `1273890c8e1` `7b3a38948f1` | sensors of the MSM8992 and their calibration, limits of the board | thresholds of the 3.10 build |
| CPU | `a465bf9d898` `38498dc15b3` | four Cortex-A53 up to 1440 MHz and two Cortex-A57 up to 1824, with the voltages measured by the chip | clock and CPR drivers of davigamer987; fuses, corners and corrections of the 3.10 kernel |
| Start | `6752c8d2d9c` `61379b191dc` `10f34430bbd` `4a17c2e83e3` | the cache interconnect asks for its voltage before the Cortex-A53 on the same rail can lower it: half of the starts hung | CPR, cpufreq and CCI drivers of davigamer987 |
| Interconnect of the CPUs | `a2e66fc1b2d` | it runs on GPLL0 while its PLL locks again, instead of the 19.2 MHz crystal; a lock that fails is told in the log and leaves it at a rate that any voltage is enough for | clock of the 3.10 kernel |
| Voltages in the log | `0ed31274dfb` `e3fb49bb2f2` | the log says which fuses the chip has and the voltages that they give, for a phone that restarts by itself while others do not. A chip that goes by its second set of fuses, which nobody has seen yet, keeps the speed it started with | the second set is the one that the 3.10 kernel looks for |
| CPUs switched off | `01fc154db68` | a cluster goes on resting with some of its CPUs switched off. The firmware counts these too before it lets a cluster go, so one that was off kept its whole cluster on | measured on a Lumia 950 XL |
| SMMUs of GPU and display | `373abdc9962` `6f1da7af446` `6138d6a3b76` | the one of the GPU comes back without old translations, as the one of the display does; both stay off when an app gives its graphics memory back while they rest, instead of being turned on twice for each buffer | the 3.10 kernel does not touch them either |
| GPU | `5ae086577af` `26f9b8c0798` | Adreno 418 and its rail | Adreno 430 work of sonic011gamer and davigamer987, on the a4xx driver of Rob Clark |
| Display | `0cfd4aa7217` `17e6e8dbfff` `590f5de036e` `85394dfe8e8` `2c5e7838779` `9863258fa25` | memory priorities, addresses of the DSI and HDMI blocks, tear check of the second link; five layers on the display controller instead of four, so that the GPU no longer draws the notification shade; 4K videos with two pipes, on time at last | display drivers of the base; values and limits of the 3.10 kernel |
| Video codec, camera IOMMU | `c74d5dc724e` `2d95ae2094d` `5a493ef0cab` | the ones of the MSM8992; the IOMMU waits for its last writes before its clocks stop, without it the cameras failed when switching between them | Venus and IOMMU drivers of davigamer987 and Dmitry Baryshkov |
| Device trees | `dafb9a28a0d` `dd51a4d3ef0` `865c584bcc6` `3648ac716a0` | what the chip has of its own; battery, haptics, sensors, touch, Wi-Fi, memory of the firmwares; modem firmware from its partition; the storage buffer of the modem where the 3.10 kernel has it, at the address of the 950 XL the phone reset | first device trees of Konrad Dybcio and Gustave Monce; panel, display controller and battery of sonic011gamer; supply and pins of the Wi-Fi of EpicLPer (Stefan Kern) in [`octagon-next`](https://github.com/EpicLPer/linux/tree/octagon-next) (`a0f402939701`), who also had the first picture on this screen with a 7.x kernel |
| Cameras | `4aafd3f3225` `3f76046ada6` `c07a810292e` `0b08e32f415` `0ecc82a87e5` `266d9aae055` `9b12bc768a7` | the front end and the image engine of the MSM8992 (VFE 4.4); a bus that was off gets its first transfer again; a start that fails no longer takes the camera away; noise reduction in the post processor (CPP), which is the one of the MSM8994 | CAMSS driver of davigamer987, whose VFE 4.6 nodes and interface the 4.4 uses, and of Linaro; registers from its VFE 4.1 and from the 3.10 build; CPP driver of davigamer987 |
| Frames that the CPU reads | `52e5fa5bfec` | the display driver holds a camera frame once for each process that opens it, seven times for a preview frame, and at every reading the caches were gone through seven times: now once for each device. With the cached camera buffers of our [minigbm](https://github.com/giannoccarol/android_external_minigbm-upstream), about 150 mA less with the preview open | system heap of the kernel; measured on the phone |
| Vibration | `4390787991c` `125527d3332` | the module ends the cycle it is in before it brakes, so short pulses all came out the same: the motor is driven in cycles of 1 ms and only the brake uses long ones; speed up and brake for the motor of this phone, slower than the one of the 950 XL. A tap on the keyboard lasts 35 ms instead of 102 | haptics driver of davigamer987; times measured with the motion sensor of the phone |
| Loudspeaker | `a291d5e087f` | the amplifier goes to sleep when its own path closes, not when any recording or other sound ends: that left it off while it was still playing | TAS2552 driver of the kernel; found on the Lumia 950 XL, measured on both phones |
| Battery level | `b8aa625451b` | read at every wake-up, with an event for Android when it is not the last one it got: over a night of sleep the level stood still | fuel gauge driver of davigamer987; measured on the phone |
| Weak battery | `2d08629da7b` `5e485fff95e` `aa3fad2a451` `0cf04421d90` | below 3.1 V the battery counts as empty, and Android has the time to shut down; the Cortex-A57 cores go down to 768 MHz when the battery gives more than 4.2 A, falls below 3.3 V or has 10% left | limits and method of the Qualcomm 3.10 drivers `qpnp-fg.c`, `bcl_peripheral.c` and `battery_current_limit.c` (Code Aurora Forum); tried on a Lumia 950 XL |
| Battery health | `b59bec6a015` `1718f250fce` `851d711efee` | the charge counter takes its scale from the battery profile; a charge from half or less up to full tells how much the battery still holds, for the health shown in the settings | fuel gauge driver of davigamer987; tried on a Lumia 950 XL |
| Wi-Fi after a crash of its firmware | `62bc90184f2` `4e579d797eb` `32410f593f7` | the phone stays awake until it is on the network again, instead of sleeping without it; it leaves the network and joins it from the start, because the firmware numbers the frames from zero and the access point drops them; a restart that a stop has cancelled no longer blocks the next one | ath10k driver, whose disconnection for the WCN3990 now serves the QCA6174 too; crashes caused on purpose on a Lumia 950 XL |
| Wi-Fi link | `1d359a714fa` `218c4ff80f4` `ea84aa2cd54` | the PCIe link rests in L1.1 and L1.2 between two packets, as with the 3.10 kernel, and no longer stops at L1: about 10 mA less with the phone awake on a network; it does not use L0s, with which both ends counted damaged packets all the time | settings of the 3.10 kernel; measured on the phone, the errors on a Lumia 950 XL |
| Wireless charging | `1e2a04466df` | the poller of the charger that looks for a missing input is off, as with the 3.10 kernel | setting of the 3.10 kernel; charger driver of Yassine Oudjana and Alejandro Tafalla |
| Serial port of the Bluetooth chip | `cadf6f9b63b` | closing the port turns both its clocks off: one of them gained a user at every sleep and never went off again | measured on the phone, it concerns every chip with this driver |

The A430 of the 950 XL has to stay on while it is hot (see below). The A418 does not: more than 3000 starts between 55 and
66 °C, each one checked with a picture, went well.

The rest of this page is the one of the Lumia 950 XL, whose work this branch is made of.

# Linux for the Lumia 950 XL (cityman), branch `lineage-24-cityman`

Mainline-based kernel used for LineageOS 24 (Android 17) on the Microsoft
Lumia 950 XL, MSM8994. It is a fork of
[msm8994-mainline/linux](https://github.com/msm8994-mainline/linux), branch
`perf` (Linux 7.3-rc2), with the commits for the Lumia on top. The kernel
documentation is in [README](../README).

Work in progress: Android boots on it with display, touch, GPU, Wi-Fi, CPU
scaling, audio, sensors, vibration, USB-C and Qi charging, hardware video decoding and
encoding, double tap to wake, NFC, the microSD card and the two cameras. The
modem starts and the GPS gets a fix. System suspend works and the Wi-Fi stays
connected meanwhile. It needs `CONFIG_PCIEPORTBUS=y`: without the port driver
the resume hangs on the PCIe controller. The Type-C port can be a USB host and
has the DisplayPort alternate mode: picture and sound reach the bridge, no dock or
monitor tried yet. Mobile data, SMS and VoLTE calls work with a SIM (one
operator tried); the audio path of the calls is in for Bluetooth headsets too, not
tried. The iris camera is missing.

## Changes of this branch

Hardware values (voltages, currents, timings, GPIOs) come from the 3.10 kernel of
the Lumia and its device tree unless a line says otherwise.

| Area | Commits | Change | Where it comes from |
|---|---|---|---|
| Logs, watchdog, restart | `5eeebd1b344` `33411177729` `90b529d3478` `20e569d4d7d` `5ef2318798e` | ramoops where the 3.10 kernel looks for it, watchdog on from the start and off in suspend, restart reason for the LK | layout of the Android4Lumia950 kernel |
| USB | `72831be739f` `1c321c1d8d5` `0f01d29e44f` | high-speed PHY setup, no LPM as a gadget, block held in reset in suspend | PHY support and node layout of davigamer987's OnePlus 2 |
| Wi-Fi | `344ffffeb32` `d71e08b5516` `e3d9c1d6cad` | QCA6174A on PCIe1, pulse of the PCIe core reset, address of the phone given by userspace | sequencing of davigamer987's OnePlus 2; the reset was found by EpicLPer (Stefan Kern) in [`octagon-next`](https://github.com/EpicLPer/linux/tree/octagon-next) (`7bedb9e31385`, `003190c3e356`), from the ACPI tables of the phone |
| CPU and GPU | `3adce9717b4` `93bb09ad66a` `a678c65665e` `694919f702d` `7ded1b5ad72` `66c0c898f95` `d118ba90edf` `ffd782a045e` `04bb30b73fa` `d624bfa4da1` `5e11cb46855` | frequencies per speed bin, idle states, power figures, GPU levels, interconnect of the clusters: at the speed the CPUs are going to, with its rail voted before they start | CPR, cpufreq, CCI and cold rail drivers of davigamer987 |
| GPU, revision 2 | `a8b92e83f34` `34a46b63c6c` `bb677d5bf87` | clock gating, power collapse of the shaders, protected mode and the right revision in the device tree: without them the GPU of an RM-1116 stopped after almost every rest; no wait for the shaders at every job | settings of the 3.10 kernel; EpicLPer measured on that phone which ones were missing |
| GPU while it is hot | `c06b879bad2` `59469ba30c7` | the A430 stays on until it is below 50 °C, at its lowest clock and without its bus votes: started hotter than 56 °C it sometimes comes up with a part of the shader processors dead. It costs 16 mA for as long as it is hot | measured on the phone |
| Cost of a CPU frequency change | `69731e9d66f` `659f0059a8a` `2bdd6ef37e8` | requests to the RPM only when a bandwidth changes, bandwidth of the CPUs voted only while awake, `down_rate_limit_us` in schedutil | the vote while awake is the one of the 3.10 kernel; the name and the idea of the limit are those of the schedutil of the Android kernels (Steve Muckle, Linaro and Google) |
| Supply of the multimedia blocks | `7d8a94c1aa5` | VDD_CX voted with the clocks of the display, cameras and video codec | levels of the 3.10 clock driver |
| Audio | `67f4bbc7900` `8ea4247c0a8` `2c7a766fd07` `8ae49051577` | ADSP power, WCD9330 with its microphones, audio pool | codec and machine drivers of davigamer987 and Android4Lumia950 |
| Headset | `02a9d51cb63` `c4b373578da` `402aa2a17cb` | detection of headsets and headphones, their buttons and microphone; voice capture on the ADSP | thresholds of the 3.10 kernel and method of its `wcd-mbhc` driver; codec driver of davigamer987 and Android4Lumia950 |
| Calls, Bluetooth voice, HDMI sound | `1ba00424943` `a1de45f5974` `a964a5ace1f` `c1c23c0648b` `ee832c4b4f3` `11ed6902188` `8536e3cc347` | PCM interfaces of the ADSP, mute of the microphone in a call, voice links of the sound card, audio of the monitor only while it shows a picture | calls on the ADSP of davigamer987; ports, clocks and pins of the 3.10 kernel |
| USB bandwidth | `24ae21b89be` `8ca37ce880e` `b4216cfc2ca` | routes between the CPUs and the USB controller in the bus map, bus votes for its data only while a cable is attached | bus levels of the 3.10 kernel |
| USB accessory | `a9983ee3e20` | accessory mode of Android, for Android Auto through the cable | the `f_accessory` function and its hooks are Google's, from the Android Common Kernel `android17-6.18` |
| Android's own parts | `4d2de188e8e` `ba4a6ba924e` `33dc0d98011` | named byte quotas (data limit, data saver and background limits on mobile data), uevents when a network becomes active or idle, CPU time of every app at every frequency for the battery usage | `xt_quota2` is the one of the Android Common Kernel `android17-6.18`, written by Sam Johnston and Jan Engelhardt for xtables-addons; the uevents of `xt_IDLETIMER` follow the same kernel; the counting of the CPU time is a short version of Google's `cpufreq_times.c` |
| SMMUs | `fb894ac2d51` `1c3fc701849` `1fb7a90c49f` `3d91447ecb0` `10907d6d648` | the one of the GPU stays off until its rail is voted; the same pages invalidated in each context; big ranges invalidated with one command, their page table entries cleaned together; the writes to a unit have arrived before its clocks stop, those of the display and of the cameras are shared with their registers | one invalidation for the whole context, as in the 3.10 kernel |
| Smoothness | `2b277c7eda6` `9f2d656d2db` | display commits at real-time priority; a worker prepares and releases the memory of the windows | real-time commits come from a series of Rob Clark of 2020 and from the display thread of the 3.10 kernel |
| Storage | `de680c11945` `70537adec16` `940a76500f7` | bus and supply votes of the SD controllers (without them the eMMC read at a third of its speed), HS400 for the eMMC, a way out of a controller reset that gets stuck | bus levels of the 3.10 kernel; the way out is the reset workaround of the Qualcomm 3.10 driver, there only on MSM8916 and MSM8992 |
| Speed | `1420917964b` `6061687fc7b` | LSE atomics optional again, boot parameters built into the kernel | |
| Restart | `dcbe0cc819e` | no deadlock in the emergency remount, which kept a restart waiting for minutes | |
| Charging and battery | `38b650e9c3d` `7a2a1d09381` `73ba4fc798c` `62b3dc957bc` `d7c89cb02f0` `b9705340231` | USB-C current from the UC120, temperature limits, battery gauge ready in 0.25 s instead of 20; Qi charging, seen by Android and with its own current limit; the contract with USB Power Delivery ports and chargers | UC120, charger and gauge drivers of Android4Lumia950; the Qi settings are those of the Qualcomm 3.10 charger driver, with the limit from the device tree of sonic011gamer (Android4Lumia950) |
| Display | `ddb3f7bc8a3` `d0d32bd1f8c` `4c0864582cc` `e3e207fb196` `8cc57f7bedd` `2810c369427` `d06f66859e3` | brightness range, link speed, end of a frame, low power mode for the always-on display, 50 ms less to switch the display on | panel driver of sonic011gamer |
| Phone held sideways | `267df205946` `6da5af7e4b7` `63d9cce9ab8` `d5162127a54` | the planes of the display turn an image by 90 degrees through the rotator of the MDP, so a video does not need the GPU; each video converted with its own colours (BT.601, BT.709, BT.2020); a 4K video on two pipes has the memory for both | the rotator follows `mdss_mdp_rotator.c`, `mdss_mdp_intf_writeback.c` and `mdss_mdp_wb.c` of the Qualcomm 3.10 kernel (Code Aurora Forum): order of the registers, limits on the bus, clocks of the ports |
| Stalled frames | `4cde4df0077` `cc371cee81f` `2d99e81223e` `3d64c959dd2` `4240f0d1803` | the DSI controller is in step before every frame, so the picture cannot stay shifted; a stalled frame is sent again before the display gets a reset; a clock lane that does not stop is forced to; memory priorities; no brightness commands while the panel is off | the recovery grows out of the one of davigamer987; controller reset, clock lane and priorities after the 3.10 kernel |
| Sensors and vibration | `22f29935a1c` `dcc0949ee42` `20ef80a35ce` `9ea7aa8bc34` `726d593095f` | power of the sensors, drive and brake of the motor; the stop always reaches the motor, short pulses start and end on time: a tap is felt for about 40 ms instead of 110 | haptics driver of davigamer987; times measured with the motion sensor of the phone |
| Side keys | `27fa91ce938` | pull-up and supply of the two stages of the camera button and of volume up | the settings the firmware gives to the other keys |
| NFC | `1032dec49b8` `50d38a11948` | `/dev/pn54x` for the PN547 | the interface is the one of the NXP `nq-nci` and `pn54x` drivers |
| Touch | `8e4509753b9` `19fb7faa288` `a297474acb9` `cb4569bcf92` `6f93c1c1c8f` `4c9fa11cc4e` `5c6890640fe` | double tap to wake, also with the always-on display; wakeup threshold of the 3.10 kernel, time between the taps settable from the device tree; no reset of the controller when the screen comes on, which lost the first touches | gesture support of davigamer987 |
| Modem, video codec | `1ee1aa27b13` `9b1fdd28447` `f75ab863513` | device tree nodes, H.264 encoder without long-term frames | drivers of davigamer987 and EpicLPer |
| Temperatures | `0f1987d03f3` | board thermistors and limits | thresholds of the 3.10 build |
| Camera flash | `4138a99624c` `ea9df5ebe24` `c7b7e08ab75` | driver of the rear flash: torch and light for a picture | registers from the 3.10 driver of hraj9258 |
| Wi-Fi in suspend | `59ce65e2285` `68c13d5438f` `d460c171f63` `1dcdd0bc62b` `13be794738a` `b95c28d930b` `92bc45e6ee4` `077e296d251` `49af8abe6f3` `be7460527cc` | no monitor interface for multicast frames, which made the firmware refuse to suspend; ARP and NS answered by the chip; wake up on the packets with an address of the phone, not on the multicast ones that many access points deliver one by one; the chip looks for the saved networks by itself while the phone sleeps, and the phone stays awake until it has joined one | the ARP and NS offload follows the one of ath11k; the search uses the network list offload that ath10k already had for net detect (Wen Gong) |
| Shorter wake-ups | `d89125ff477` `3562e696750` `734e1712039` | no waits for the power of a Wi-Fi chip that kept it; FM radio off, its driver speaks to another chip and waited 110 ms at every wake-up | |
| Clocks in sleep | `3feef7f4a8f` `93c25bd2411` `13078b4f38c` | the interface clock of the DSI PHY goes off with the always-on display too; the I2C and SPI controllers no longer keep their clocks after the first sleep | |
| USB host | `33ec2b7e847` `5ad7436d91d` `b4c542ccf3b` `aca5453a5df` `ff835953044` | 5 V boost of the PMI8994, OTG of the charger, VBUS and PHY for the role, source role of the UC120 | charger and UC120 drivers of Android4Lumia950 |
| Video out | `376805decc2` `3a34af91d7d` `d81935be8b9` `8cf579126ad` `2cc55b4bd29` `a095171e8df` `7b788f9a225` | HDMI PHY of MSM8994, the ANX7816/7818 behind the Type-C port, USB Power Delivery with the DisplayPort alternate mode in the UC120 driver, lane switch, layers flushed before the output starts | PHY sequences of the Qualcomm 3.10 kernel; order of the link training, video and audio from the SlimPort driver of Analogix in the kernel of the LG G4 ([android_kernel_lge_msm8992](https://github.com/LineageOS/android_kernel_lge_msm8992), `d25caae7761f`); registers and roles of the UC120 from the WOA-Project drivers below; the USB PD part follows the one we wrote for the 3.10 kernel |
| Cameras | `da012c087ae` `b93d79b5b52` `ad68a5f28ce` `037ab3fe104` `3b9f0e0a8e0` `9c45823c5ad` `5d1d212340c` `5eb1cf52729` `4619a42fdbc` `8c283266181` `b564c690c12` `b3e0e7c9cb1` `37186c667a9` `945cc72fb94` | drivers of the IMX230, the VS6955 and the lens; CPP buffers in one mapping; raw frames next to the processed ones; settings of the image processor applied to the image they are for; the preview no longer stops after a few pictures; a sensor that does not answer the first time is asked again, one that stays silent does not take the other camera with it, and a start that fails leaves the camera usable | CAMSS, image processor and CPP drivers of davigamer987; register tables of the IMX230 and lens protocol from the 3.10 work of hraj9258, with Rohm's `bu63165.c` as a model |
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
- **Qualcomm** and the **Code Aurora Forum** (Adrian Salido-Moreno, Sree Sesha
  Aravind Vadrevu, Ujwal Patel, Ingrid Gallardo, Jayant Shekhar and others): the
  display driver of the 3.10 kernel, `drivers/video/msm/mdss`, which the rotator
  follows, and so do the recovery of the stalled frames and the memory priorities.
- **Rob Clark** and the contributors of drm/msm: the MDP5 driver all this is written on.
- **EpicLPer** (Stefan Kern): IPA v2 driver and BAM DMA changes in this base,
  `octagon-next`, the reference for Wi-Fi on the Lumia, and the tests on an RM-1116
  behind the GPU, display and camera fixes of December 26.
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
- **Google**, [Android Common Kernel](https://android.googlesource.com/kernel/common):
  the USB accessory function (`android_f_accessory.c`) and its hooks, the uevents
  of `xt_IDLETIMER`, the CPU time of the uids (`cpufreq_times.c`).
- **Sam Johnston** and **Jan Engelhardt**
  ([xtables-addons](https://inai.de/projects/xtables-addons/)): the `xt_quota2`
  match, in the version of the Android Common Kernel.
- **LineageOS** ([kernel configs](https://github.com/LineageOS/android_kernel_mainline_configs))
  and the **Android Open Source Project**: the configuration fragments used for
  the Android build.
- **lk2nd** ([msm8916-mainline](https://github.com/msm8916-mainline/lk2nd),
  Stephan Gerhold and contributors) and its Android4Lumia950 fork: the
  bootloader that starts this kernel.
- **Linus Torvalds** and all the contributors of the Linux kernel.

If your work is here and your name is not, tell me and I will add it.
