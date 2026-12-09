.. description::

   Apollo MxFE Quad, 16-Bit, 28GSPS RF DAC and Quad, 12-Bit, 20 GSPS RF ADC
   Linux driver.


.. _ad9088:

AD9084/AD9088
=============

The Apollo mixed signal front-end (MxFE®) is a highly integrated device with a
16-bit, 28/16 GSPS maximum sample rate, RF digital-to-analog converter (DAC)
core, and 12-bit, 20/8 GSPS maximum sample rate, RF analog-to-digital converter
(ADC) core. The :adi:`AD9084` supports four transmit channels and four
receive channels; the :adi:`AD9088` supports eight of each. The
:adi:`AD9084`/:adi:`AD9088` is well suited for applications requiring
both wideband ADCs and DACs to process signal(s) having wide instantaneous
bandwidth. The device features a 48 lane, 28.1/32.51 Gbps JESD204C or 16/20 Gbps
JESD204B data transceiver port, an on-chip clock multiplier, and a digital
signal processing (DSP) capability targeted at either wideband or multi-band,
direct to RF applications. The :adi:`AD9084`/:adi:`AD9088` also features
a bypass mode that allows the full bandwidth capability of the ADC and/or DAC
cores to bypass the DSP datapaths. The device also features low latency loopback
and frequency hopping modes targeted at phased array radar systems and
electronic warfare applications.

Supported Devices
-----------------

* :adi:`AD9084`
  (:adi:`Data Sheet <media/en/technical-documentation/data-sheets/ad9084.pdf>`)
* :adi:`AD9088`
  (:adi:`Data Sheet <media/en/technical-documentation/data-sheets/ad9088.pdf>`)

Evaluation Boards
-----------------

* | :adi:`EVAL-AD9084`
  | :adi:`User Guide (UG-2326) <media/en/technical-documentation/user-guides/eval-ad9084-ad9088-ug-2326.pdf>`

Description
-----------

During normal device initialization, the AD9088 performs extensive calibration of ADCs, SERDES transceivers, and clock conditioning. This process can take considerable time. The calibration data management feature allows you to:

* Save all calibration data to a binary file
* Restore calibration data from file during driver probe
* Skip time-consuming calibration procedures on subsequent boots
* Maintain factory or field calibration data

Source Code
-----------

Is the driver in mainland? :red:`No`.

The driver is divided into two groups: The API, and the Linux driver. The API
is as an abstraction layer between the application and the hardware and is
agnostic processor and operating system integration. The Linux Driver uses the
API to connect the device to the Linux Kernel subsystems.

.. note::

   The standalone sources for the API can be requested at :adi:`AD9084` main
   page.

Linux Driver

* :git+linux:`ad9088.c <main:drivers/iio/trx-rf/ad9088/ad9088.c>` - Main driver
* :git+linux:`ad9088.h <main:drivers/iio/trx-rf/ad9088/ad9088.h>` - Driver header
* :git+linux:`ad9088_dt.c <main:drivers/iio/trx-rf/ad9088/ad9088_dt.c>` - Device tree parsing
* :git+linux:`ad9088_bmem.c <main:drivers/iio/trx-rf/ad9088/ad9088_bmem.c>` - Buffer memory interface
* :git+linux:`ad9088_cal.c <main:drivers/iio/trx-rf/ad9088/ad9088_cal.c>` - Calibration save/restore
* :git+linux:`ad9088_debugfs.c <main:drivers/iio/trx-rf/ad9088/ad9088_debugfs.c>` - Debugfs interface
* :git+linux:`ad9088_fft.c <main:drivers/iio/trx-rf/ad9088/ad9088_fft.c>` - FFT sniffer support
* :git+linux:`ad9088_ffh.c <main:drivers/iio/trx-rf/ad9088/ad9088_ffh.c>` - Fast frequency hopping
* :git+linux:`ad9088_fsrc.c <main:drivers/iio/trx-rf/ad9088/ad9088_fsrc.c>` - Fractional sample rate converter
* :git+linux:`ad9088_jesd204_fsm.c <main:drivers/iio/trx-rf/ad9088/ad9088_jesd204_fsm.c>` - JESD204 FSM callbacks
* :git+linux:`ad9088_mcs.c <main:drivers/iio/trx-rf/ad9088/ad9088_mcs.c>` - MCS calibration
* :git+linux:`ad9088_cal_dump.c <main:tools/iio/ad9088_cal_dump.c>` - Calibration dump tool

API:

* :git+linux:`adi_inc <main:drivers/iio/trx-rf/ad9088/adi_inc>`
* :git+linux:`adi_utils <main:drivers/iio/trx-rf/ad9088/adi_utils>`
* :git+linux:`private <main:drivers/iio/trx-rf/ad9088/private>`
* :git+linux:`public <main:drivers/iio/trx-rf/ad9088/public>`

Calibration-related source files:

* :git+linux:`ad9088_cal.c <main:drivers/iio/trx-rf/ad9088/ad9088_cal.c>` - Calibration save/restore implementation
* :git+linux:`ad9088_cal.h <main:drivers/iio/trx-rf/ad9088/ad9088.h>` - Calibration data structures
* :git+linux:`ad9088_cal_dump.c <main:tools/iio/ad9088_cal_dump.c>` - Calibration dump tool

Adding Linux driver support
---------------------------

Kernel configuration
~~~~~~~~~~~~~~~~~~~~

Configure kernel with ``make menuconfig``
(alternatively use ``make xconfig`` or ``make qconfig``).

.. code:: text

   Linux Kernel Configuration
       Device Drivers  --->
           <*> JESD204 High-Speed Serial Interface Framework
       <*> Industrial I/O support --->
           --- Industrial I/O support
            -*-   Enable buffer support within IIO
            <*>     IIO callback buffer used for push in-kernel interfaces
            -*-     Industrial I/O DMA buffer infrastructure
            -*-     Industrial I/O DMA buffer integration with DMAEngine
            [*]       Enables I/O DMA buffer legacy MMAP support
            -*-     Industrial I/O HW buffering
            -*-     Industrial I/O buffering based on kfifo
            -*-     Industrial I/O triggered buffer support
            -*-   Enable IIO configuration via configfs
            -*-   Enable triggered sampling support
            <*>   Enable software IIO device support
            <*>   Enable software triggers support
            <*>   Enable triggered events support
            <*>   Analog Devices AXI ADXCVR PHY Support
            <*>   Generic AXI JESD204B configuration driver
            <*>   Analog Devices AXI JESD204B TX Support
            <*>   Analog Devices AXI JESD204B RX Support
            <*>   Analog Devices Generic IIO fake device driver
                  Light sensors  --->
                  Logic Analyzers  --->
            <*>   AXI AION Trigger support

              Analog to digital converters --->
            -*- Analog Devices High-Speed AXI ADC driver core
                    <*> Analog Devices AD9088 and similar Mixed Signal Front End (MxFE)

       Frequency Synthesizers DDS/PLL  --->
               Direct Digital Synthesis  --->
                <*> Analog Devices CoreFPGA AXI DDS driver
           Clock Generator/Distribution  --->
                        <*> Analog Devices HMC7044, HMC7043 Clock Jitter Attenuator with JESD204B
                        <*> Analog Devices ADF4030 10-Channel Precision Synchronizer

       <*>   JESD204 High-Speed Serial Interface Support  --->
           --- JESD204 High-Speed Serial Interface Support
           <*>   Analog Devices AXI ADXCVR PHY Support
           <*>   Analog Devices AXI JESD204B TX Support
           <*>   Analog Devices AXI JESD204B RX Support


Devicetree configuration
~~~~~~~~~~~~~~~~~~~~~~~~

The following example devicetrees are provided:

* :git+linux:`AD9084-VCU118 RevB <main:arch/microblaze/boot/dts/vcu118_quad_ad9084_revB.dts>`: vcu118_quad_ad9084_revB.dts
* :git+linux:`AD9084-VCU118 26p4 RevB Ext <main:arch/microblaze/boot/dts/vcu118_quad_ad9084_26p4_revB_ext.dts>`: vcu118_quad_ad9084_26p4_revB_ext.dts
* :git+linux:`AD9084-VCU118 26p4 RevB <main:arch/microblaze/boot/dts/vcu118_quad_ad9084_26p4_revB.dts>`: vcu118_quad_ad9084_26p4_revB.dts
* :git+linux:`AD9084-VCU118 204C_M4_L8_NP12_16p2_6x1 <main:arch/microblaze/boot/dts/vcu118_ad9084_204C_M4_L8_NP12_16p2_6x1.dts>`: vcu118_ad9084_204C_M4_L8_NP12_16p2_6x1.dts
* :git+linux:`AD9084-VCU118 ad9084 <main:arch/microblaze/boot/dts/vcu118_ad9084.dts>`: vcu118_ad9084.dts
* :git+linux:`AD9084-VCU118 RevB Ext <main:arch/microblaze/boot/dts/vcu118_quad_ad9084_revB_ext.dts>`: vcu118_quad_ad9084_revB_ext.dts
* :git+linux:`AD9084-VCU118 204C_M4_L2_NP16_20p0_8x4 RevB <main:arch/microblaze/boot/dts/vcu118_quad_ad9084_204C_M4_L2_NP16_20p0_8x4_revB.dts>`: vcu118_quad_ad9084_204C_M4_L2_NP16_20p0_8x4_revB.dts
* :git+linux:`AD9084-VCU118 204C_M4_L8_NP16_20p0_4x4 <main:arch/microblaze/boot/dts/vcu118_ad9084_204C_M4_L8_NP16_20p0_4x4.dts>`: vcu118_ad9084_204C_M4_L8_NP16_20p0_4x4.dts
* :git+linux:`AD9084-VCK190 <main:arch/arm64/boot/dts/xilinx/versal-vck190-reva-ad9084.dts>`: versal-vck190-reva-ad9084.dts
* :git+linux:`AD9084-VCK190 204C_M4_L4_NP16_20p0_4x4 <main:arch/arm64/boot/dts/xilinx/versal-vck190-reva-ad9084-204C-M4-L4-NP16-20p0-4x4.dts>`: versal-vck190-reva-ad9084-204C-M4-L4-NP16-20p0-4x4.dts

Profile
^^^^^^^

* ``adi,device-profile-fw-name``: Set the profile firmware to use.

See :ref:`apollo profile` for more information.

Calibration
^^^^^^^^^^^

* ``adi,device-calibration-data-name``: Set the calibration data firmware file
  to load during driver probe. This enables automatic calibration restore from
  a previously saved calibration file, significantly reducing boot time.

If not present, the driver performs normal initialization with full calibration.
See :ref:`calibration data management` for more information.

Bring-up
^^^^^^^^

* ``adi,delayed-serdes-jrx-cal-en``: Run SERDES calculation during the
  "link running" phase instead of the earlier "clocks enable" phase.

Format
^^^^^^

* ``adi,rx-real-channel-en``: Disable complex Q/I samples for RX path.
* ``adi,tx-real-channel-en``:  Disable complex Q/I samples for RX path.

In practice, doesn't set the channel modifier, treating each channel as
independent real channel.
If not present, even number are I samples, and odd Q samples.

Trigger
^^^^^^^

* ``adi,trigger-sync-en``: Enable trigger synchronization.
* ``adi,trig-req-gpio``: Set the GPIO that trigger Enable trigger synchronization.
  If not provided, the SPI trigger will be used for trigger synchronization.

If the option is enabled and no trigger is provided, the synchronization will
time out.

Detailed topics
^^^^^^^^^^^^^^^


.. toctree::
   :caption: The following sections describe these topics:
   :titlesonly:

   mcs
   gpio
   fsrc

Topology
^^^^^^^^

* ``adi,side-b-use-seperate-tpl-en``: Set side B to use own transport layer.
* ``adi,standalone-enable``: Allocate own IIO device to device.
  Top device always allocates IIO device through ``axiadc_converter``,
  therefore has no effect on it.
* ``adi,multidevice-instance-count``: Define the **total** number of devices in
  the system on the main device.
  Only present if the subordinates uses ``adi,standalone-enable``.

``adi,multidevice-instance-count`` is a companion of the ``adi,standalone-enable``
attribute.
For a topology of 4 devices, the main device has it set to 4, and the 3 subordinates
contain the latter attribute.

SPI
^^^

* ``adi,spi-3wire-enable``: Use 3-wire SPI for SPI0.

HSCI
^^^^

A few options are available to tune the HSCI interface.

* ``adi,axi-hsci-connected``: Sets the HSCI controller for the HSCI interface.
  If absent, only SPI is used to communicate with the device, considerably slower.
* ``adi,hsci-auto-linkup-mode-en``: Enable HSCI auto-linkup mode.
* ``adi,hsci-disable-after-boot-en``: Use SPI as the interface after initial device initialization.

GPIO
^^^^

* ``adi,gpio-exports``: Expose a list of the 30s device GPIOs into a GPIO controller.

A more detailed usage is provided :ref:`here <ad9088 gpio>`.

.. _apollo fft:

Spectrum Sniffer
^^^^^^^^^^^^^^^^

* ``interrupt-names``: ``fft_done_A"`` and ``fft_done_B`` for the spectrum
  sniffer interrupt signal for side a and b, respectively.

A more detailed usage is provided :ref:`here <apollo fft>`.

.. _apollo clock-plan:

Clock plan
~~~~~~~~~~

The device profile, devicetree and HDL build must agree on the sampling and
JESD204 rates. For JESD204C, each multiblock contains 32 blocks of 66 bits.
With ``E`` multiblocks per extended multiblock:

.. code:: text

   device clock (MCLK) = dev_clk_freq_Hz of the device profile
   link clock          = lane rate / 66
   LEMC                = lane rate / (66 * 32 * E) = link clock / (32 * E)
   internal SYSREF     = MCLK / (divG * internal_sysref_prd_digclk_cycles)
   SYSREF              = internal SYSREF / n,  n integer

The driver sets ``dev_clk`` from the profile's ``dev_clk_freq_Hz``. The
``mcs_cfg.internal_sysref_prd_digclk_cycles_*`` fields set the internal SYSREF
period; ``divG`` is 8 when ``clk_cfg.clocking_mode`` is 0, and 4 otherwise.
For example, 20 GHz / (8 * 256) gives 9.765625 MHz, the LEMC frequency for
20.625 Gbps with ``E`` = 1. The external SYSREF period must be an integer
multiple of the internal SYSREF period. See :ref:`ad9088 mcs` for alignment
and trigger synchronization.

On 32-bit MicroBlaze, clock callbacks that return a signed ``long`` cannot
represent rates above 2147483647 Hz. The ADF4382 driver therefore exposes its
rate divided by 10 to the clock framework, on every architecture. Every AD9084
node, including the Versal ones, uses ``dev_clk-clock-scales = <1 10>`` to
convert it back to Hz. Provider and consumer scales must match.

Single AD9084
^^^^^^^^^^^^^

The VCU118 (``vcu118_ad9084*.dts``) and Versal
(``versal-*-ad9084*.dts``) single-board designs use a 125 MHz reference.
The diagram shows the default HMC7044 PLL2 rate and FPGA clock dividers:

.. mermaid::

   flowchart LR
       ref["125 MHz"] --> pll["ADF4382"]
       pll -->|"dev_clk"| apollo["AD9084"]
       ref --> hmc["HMC7044 PLL2<br/>2.5 GHz"]
       hmc -->|"out8, 9, 11, 12 /8"| core["FPGA device clocks<br/>312.5 MHz"]
       hmc -->|"out10 /8"| gt["FPGA transceiver reference<br/>312.5 MHz"]
       hmc -->|"out1 /20: REFIN"| sync["ADF4030<br/>WITH_AION only"]
       hmc -->|"out3: BSYNC 0"| sync
       sync -->|"SYSREF"| apollo

``HMC7044_PLL2_FREQ`` sets the PLL2 rate. On Versal,
``HMC7044_CORE_CLK_DIV`` sets the FPGA clock dividers. ``WITH_AION`` enables
the ADF4030 and JESD204 subclass 1.

The FPGA link clock depends on the carrier:

* **VCU118**: ``XCVR_PROGDIV_CLK`` selects the transceiver's lane-rate-derived
  clock, not the HMC7044 reference. The
  ``vcu118_ad9084_204C_M4_L8_NP16_20p0_4x4.dts`` profile runs at 10.3125 Gbps:
  its link clock is 156.25 MHz, while its FPGA device clocks are 312.5 MHz.
  Rate changes remain limited by the transceiver configuration in the HDL.
* **Versal**: the lane rate and the link clock are set by the bitstream, and
  the devicetree describes them as fixed clocks, ``AD9084_RX_LANERATE_KHZ``,
  ``AD9084_TX_LANERATE_KHZ``, ``AD9084_RX_LINK_CLK`` and
  ``AD9084_TX_LINK_CLK``. They must match the bitstream and the device
  profile, for example 20.625 Gbps and a 312.5 MHz link clock.

Quad AD9084
^^^^^^^^^^^

On the quad board, J1 supplies the reference for the ADF4382 sampling clocks
and the ADF4351 external VCO. The LTC6952 divides the VCO output to generate
the FPGA clocks.

Each variant defines its rates before including
``vcu118_quad_ad9084_revB.dts``, which calculates the output dividers.
Despite their ``_MHz`` suffix, all frequency macros below are in Hz:

.. list-table::
   :header-rows: 1

   * - Macro
     - Description
   * - ``FREQ_J1_MHz``
     - Reference on J1, in Hz. It is a fixed clock, so it must match the
       signal generator exactly.
   * - ``ADF4382_FREQ_Hz``
     - Sampling clock, must match ``dev_clk_freq_Hz`` of the device profile.
   * - ``EXT_VCO_FREQ``
     - ADF4351 output, the LTC6952 VCO.
   * - ``FPGA_REFCLK_CLK_MHz``
     - Transceiver reference. The transceivers use
       ``adi,out-clk-select = <XCVR_REFCLK>``, so it is also the link clock.
   * - ``TX_CORE_CLK_MHz``, ``RX_CORE_CLK_MHz``
     - FPGA device clocks.
   * - ``SYSREF_CLK_MHz``
     - SYSREF frequency.
   * - ``DEVICE_PROFILE_NAME``
     - Device profile, see :ref:`apollo profile`.

The 20 GSPS clock plan uses J1 at 312.5 MHz:

.. mermaid::

   flowchart TB
       j1["J1: 312.5 MHz"] --> dist["LTC6953"]
       dist -->|"out0..3 /1"| pll["4 × ADF4382<br/>×64 = 20 GHz"]
       pll -->|"dev_clk"| apollo["4 × AD9084"]
       dist -->|"out10 /20<br/>15.625 MHz"| vco["ADF4351<br/>2.5 GHz"]
       dist -->|"out8 /4<br/>REFIN: 78.125 MHz"| ltc["LTC6952"]
       vco -->|"VCOIN"| ltc
       dist -->|"out9 /32"| srq["LTC6952 EZS SRQ"]
       dist -->|"out6, 7 /32"| aux["AION BSYNC, J50/J51<br/>9.765625 MHz"]
       ltc -->|"out2 /8"| gt["FPGA reference / link clock<br/>312.5 MHz"]
       ltc -->|"out3, 4 /8"| core["FPGA TX / RX device clocks<br/>312.5 MHz"]
       ltc -->|"out5 /200: REFIN<br/>12.5 MHz"| sync["ADF4030"]
       ltc -->|"out6 /256: BSYNC 8"| sync
       ltc -->|"out7 /256"| ext["J48/J49<br/>9.765625 MHz"]
       sync -->|"SYSREF: 9.765625 MHz"| apollo

The base, ``26p4`` and ``20p0_8x4`` devicetrees use these rates. In each case,
``E`` = 1 and external SYSREF, internal SYSREF and LEMC have the same frequency:

.. list-table::
   :header-rows: 1

   * - Clock
     - Base
     - 26p4
     - 20p0_8x4
   * - Lane rate
     - 13.2 Gbps
     - 26.4 Gbps
     - 20.625 Gbps
   * - J1
     - 400 MHz
     - 400 MHz
     - 312.5 MHz
   * - ADF4382 (J1 x N)
     - 12.8 GHz (x32)
     - 12.8 GHz (x32)
     - 20 GHz (x64)
   * - ``EXT_VCO_FREQ``
     - 2 GHz
     - 2 GHz
     - 2.5 GHz
   * - FPGA reference and device clocks
     - 200 MHz (/10)
     - 400 MHz (/5)
     - 312.5 MHz (/8)
   * - SYSREF
     - 6.25 MHz
     - 12.5 MHz
     - 9.765625 MHz
   * - LTC6953 SYSREF divider
     - 64
     - 32
     - 32
   * - LTC6952 SYSREF divider
     - 320
     - 160
     - 256
   * - LTC6952 REFIN
     - 100 MHz
     - 100 MHz
     - 78.125 MHz
   * - ADF4351 REFIN
     - 20 MHz
     - 20 MHz
     - 15.625 MHz

When choosing other rates, check the divider ratios before building the DTS.
Integer division silently truncates them: 400 MHz / 9.765625 MHz becomes 40
rather than 40.96, producing 10 MHz. This is why the 20 GSPS plan uses
312.5 MHz on J1 and a 2.5 GHz VCO.

The LTC6952 and LTC6953 divider is ``M = (MP + 1) * 2^MD``. The driver accepts
1 through 32, or 17 through 32 multiplied by a power of two up to 64. Other
dividers fail with ``-EINVAL``. With the ADF4382 reference divider at one,
J1 is also the PFD frequency; above 250 MHz, only integer-N operation is
available.

For the external VCO, the base DTS pairs ``clock-scales = <1 10>`` on the
ADF4351 with ``vcoin-clock-scales = <1 10>`` on the LTC6952. Without scaling,
a 2.5 GHz VCO can make the LTC6952 probe fail with ``-EINVAL`` on MicroBlaze.

Use ``vcu118_quad_ad9084_204C_M4_L2_NP16_20p0_8x4_revB.dts`` as the 20 GSPS,
M4 L2 NP16 S1 example. The device profile and HDL must use the same link
parameters.

Use the hdl project
:git+hdl:`ad_xband16_ebz <dev_quad_apollo:projects/ad_xband16_ebz>`:

.. code:: bash

   # vcu118_quad_ad9084_204C_M4_L2_NP16_20p0_8x4_revB.dts
   make JESD_MODE=64B66B RX_RATE=20.625 TX_RATE=20.625 \
       RX_JESD_M=8 TX_JESD_M=8 RX_JESD_L=4 TX_JESD_L=4

   # vcu118_quad_ad9084_26p4_revB*.dts
   make JESD_MODE=64B66B RX_RATE=26.4 TX_RATE=26.4 \
       RX_JESD_M=8 TX_JESD_M=8 RX_JESD_L=4 TX_JESD_L=4


Driver testing
--------------

This device can be found under */sys/bus/iio/devices/*

One way to check if the device and driver are present is using **iio_info**:

.. shell::
   :no-path:

   $iio_info
        iio:device0: ad4052 (buffer capable)
                1 channels found:
                        voltage0:  (input, index: 0, format: le:s16/32>>0)
                        2 channel-specific attributes found:
                                attr  0: raw value: 12167
                                attr  1: sampling_frequency value: 1000000
                1 device-specific attributes found:
                                attr  0: waiting_for_supplier value: 0
                3 buffer-specific attributes found:
                                attr  0: data_available value: 0
                                attr  1: direction value: in
                                attr  2: length_align_bytes value: 8
                1 debug attributes found:
                                debug attr  0: direct_reg_access value: 0x10
                No trigger on this device

You can go to the device folder using:

.. shell::
   :no-path:

   $cd $(grep -rw /sys/bus/iio/devices/*/name -e "ad9088" -l | xargs dirname)


.. collapsible:: In the folder there are several files that can set specific device attributes:

   .. shell::

      /sys/bus/iio/devices/iio:device8
      $ls -l
       total 0
       drwxr-xr-x 2 root root    0 Feb 11 15:17 buffer
       drwxr-xr-x 2 root root    0 Feb 11 15:17 buffer0
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 calibration_data
       --w------- 1 root root 4096 Feb 11 15:17 cfir_config
       -r--r--r-- 1 root root 4096 Feb 11 15:17 dev
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_temp0_input
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_temp0_label
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_cfir_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_cfir_profile_sel
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_channel_6db_digital_gain_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_channel_bmem_sample_delay
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_channel_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_channel_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_channel_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_channel_nco_test_tone_scale
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_cnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_cnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_cnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_cnco_select
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_fnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_fnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_fnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_ffh_fnco_select
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_label
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_loopback
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_main_bmem_sample_delay
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_main_hb1_6db_digital_gain_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_main_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_main_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_main_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_main_nco_test_tone_scale
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_main_tb1_6db_digital_gain_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_nyquist_zone
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_sampling_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_i_test_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_cfir_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_cfir_profile_sel
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_channel_6db_digital_gain_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_channel_bmem_sample_delay
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_channel_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_channel_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_channel_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_channel_nco_test_tone_scale
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_cnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_cnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_cnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_cnco_select
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_fnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_fnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_fnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_ffh_fnco_select
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_label
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_loopback
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_main_bmem_sample_delay
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_main_hb1_6db_digital_gain_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_main_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_main_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_main_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_main_nco_test_tone_scale
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_main_tb1_6db_digital_gain_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_nyquist_zone
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_sampling_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage0_q_test_mode
       ...
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_adc_frequency
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_channel_nco_frequency_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_channel_nco_mixer_mode_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_loopback_available
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_main_nco_frequency_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_main_nco_mixer_mode_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_nyquist_zone_available
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_sampling_frequency
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_sampling_mode_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 in_voltage_test_mode_available
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 jesd204_fsm_ctrl
       -r--r--r-- 1 root root 4096 Feb 11 15:17 jesd204_fsm_error
       -r--r--r-- 1 root root 4096 Feb 11 15:17 jesd204_fsm_paused
       --w------- 1 root root 4096 Feb 11 15:17 jesd204_fsm_resume
       -r--r--r-- 1 root root 4096 Feb 11 15:17 jesd204_fsm_state
       -r--r--r-- 1 root root 4096 Feb 11 15:17 loopback1_blend_available
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 loopback1_blend_side_a
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 loopback1_blend_side_b
       -r--r--r-- 1 root root 4096 Feb 11 15:17 name
       lrwxrwxrwx 1 root root    0 Feb 11 15:17 of_node -> ../../../../../firmware/devicetree/base/fpga-axi@0/axi-ad9084-rx-hpc@a4a10000
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_cfir_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_cfir_profile_sel
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_channel_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_channel_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_channel_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_channel_nco_test_tone_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_channel_nco_test_tone_scale
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_cnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_cnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_cnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_cnco_select
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_fnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_fnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_fnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_ffh_fnco_select
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_invsinc_en
       -r--r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_label
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_main_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_main_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_main_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_main_nco_test_tone_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_i_main_nco_test_tone_scale
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_cfir_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_cfir_profile_sel
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_channel_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_channel_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_channel_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_channel_nco_test_tone_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_channel_nco_test_tone_scale
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_cnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_cnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_cnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_cnco_select
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_fnco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_fnco_index
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_fnco_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_ffh_fnco_select
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_invsinc_en
       -r--r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_label
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_main_nco_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_main_nco_mixer_mode
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_main_nco_phase
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_main_nco_test_tone_en
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage0_q_main_nco_test_tone_scale
       ...
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage_channel_nco_frequency_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 out_voltage_channel_nco_mixer_mode_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 out_voltage_dac_frequency
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage_main_nco_frequency_available
       -r--r--r-- 1 root root 4096 Feb 11 15:17 out_voltage_main_nco_mixer_mode_available
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 out_voltage_sampling_frequency
       --w------- 1 root root 4096 Feb 11 15:17 pfilt_config
       drwxr-xr-x 2 root root    0 Feb 11 15:17 power
       drwxr-xr-x 2 root root    0 Feb 11 15:17 scan_elements
       lrwxrwxrwx 1 root root    0 Feb 11 15:17 subsystem -> ../../../../../bus/iio
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 sync_start_enable
       -r--r--r-- 1 root root 4096 Feb 11 15:17 sync_start_enable_available
       -rw-r--r-- 1 root root 4096 Feb 11 15:17 uevent
       -r--r--r-- 1 root root 4096 Feb 11 15:17 waiting_for_supplier

Calibration data is accessed via a binary sysfs attribute:

.. code:: text

   /sys/bus/iio/devices/iio:deviceX/calibration_data

.. _apollo profile:

Device profile
~~~~~~~~~~~~~~

The device profiles can be generated with the profile generator tool that is
part of the :adi:`ACE` Evaluation Software. Profile modifications can be done
through :external+pyadi-jif:doc:`pyadi-jif <index>`.
In particular, the a Python Jupyter Notebook at :git+pyadi-jif:`examples/triton/triton_vcu118.ipynb`
guides you through the profile generation and modification, with sample files
at the :git+pyadi-jif:`directory of the notebook <examples/triton>`.
During runtime, some profile options are reconfigured, such as
:ref:`apollo ffh`.

With the device profile generated, compile into the kernel by adding it to the
*firmware* folder and appending too the ``CONFIG_EXTRA_FIRMWARE`` kernel
symbol. The *firmware* folder is set by the symbol
``CONFIG_EXTRA_FIRMWARE_DIR``, if it is set to something else, add to that path
instead. Then, update devicetree property ``adi,device-profile-fw-name``.

You can have multiple profiles compiled into the kernel image by passing
multiple profile paths, however only one set in the devicetree property.
Consider using devicetree overlays to swapping profiles.

General IIO and driver conventions
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Controlling the MxFE is done via the IIO sysfs interface. For convenience users
can use :external+system-level:ref:`libiio` and its various programming
languages bindings.

The MxFE IIO device under /sys/bus/iio/devices/iio:deviceX features a set of
channels and device attributes, which are explained here. Some basic, but
important concepts are explained in the bullet list below:

* Channels prefixed with ``**in_**voltageX`` apply to Receive (RX) ADC data paths.
* Channels prefixed with ``**out**_voltageX`` apply to Transmit (TX) DAC data paths.
* Each channel has a complex modifier ``in_voltageX_**i**`` and
  ``in_voltageX_**q**`` or ``out_voltageX_**i**`` and ``out_voltageX_**q**``.
  Controlling a channel attribute for the ``i`` modified channel will
  simultaneously control the ``q`` modified channel and vice versa. So,
  writing/reading only needs to happen once, since they are mirrored. The
  complex IQ modifiers are only important for the data buffers, sine I & Q are
  individual data components.
* IIO channels ``[in|out]_voltageX`` apply to the channelizer data paths (Fine DDC/DUC).

  - Each IIO channel has some ``[in|out]_voltageX_[i|q]_**channel**_[attributes]``
  - In case the channelizer data paths (Fine DDC/DUC) are bypassed
    (decimation=1 or interpolation=1), the X still applies to a data path.

* Each channelizer data path (FDDC, FDUC) connects at least to one Coarse
  DDC/DUC (CDDC/CDUC), which maps then to one or more ADCs/DACs depending on
  configuration. These are called main data paths and are controlled via the
  ``[in|out]_voltageX_[i|q]_**main**_[attributes]`` attributes.

  - Be aware, since multiple channels can map to the same main data path
    (CDDC/CDUC), changing a main attribute of one channel will also update same
    attribute of any other channel that maps to the same main data path
    (CDDC/CDUC).
  - The crossbar mapping between Fine and Coarse Digital Up/Down Converters,
    ADCs/DACs is defined in the device tree.

* Device attributes (without ``**in_**voltageX``or ``**out_**voltageX`` prefix)
  apply to the entire device.

Show channel name
~~~~~~~~~~~~~~~~~

The channel label contains the data path and it is shown with:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $cat in_voltage2_q_label
    Side-B:FDDC0->CDDC0->ADC0

ADC Rate
~~~~~~~~

What: ``in_voltage_adc_frequency``

Read only attribute which returns the RX ADC rate Hz.

.. shell::

   /sys/bus/iio/devices/iio:device2
   $cat in_voltage_adc_frequency
    4000000000

RX Sample Rate
~~~~~~~~~~~~~~

What: ``in_voltage_sampling_frequency``

Read only attribute which returns the RX digital IQ base-band rate in
Hz. This must not be confused with the ADC rate, which is
(Main_decimation \* Channel_decimation) time higher. Main_decimation,
Channel_decimation are defined in the device tree.

in_voltage_sampling_frequency = :math:`in\_voltage\_adc\_frequency / (Main\_decimation * Channel\_decimation)`

.. shell::

   /sys/bus/iio/devices/iio:device2
   $cat in_voltage_sampling_frequency
    250000000

DAC Rate
~~~~~~~~

What: ``out_voltage_dac_frequency``

Read only attribute which returns the TX DAC rate Hz.

.. shell::

   /sys/bus/iio/devices/iio:device2
   $cat out_voltage_dac_frequency
    20000000000

TX Sample Rate
~~~~~~~~~~~~~~

What: ``out_voltage_sampling_frequency``

Read only attribute which returns the TX digital IQ baseband rate in
Hz. This must not be confused with the DAC rate, which is
(Main_interpolation \* Channel_interpolation) time higher.
Main_interpolation, Channel_interpolation are defined in the device
tree.

out_voltage_sampling_frequency = :math:`f_{DAC} / ({Main\_interpolation} * {Channel\_interpolation}`)

.. shell::

   /sys/bus/iio/devices/iio:device2
   $cat out_voltage_sampling_frequency
    250000000

NCO Frequency Control
~~~~~~~~~~~~~~~~~~~~~

Main Data Path
^^^^^^^^^^^^^^

What: ``[in|out]_voltageX_[i|q]_main_nco_frequency``

Sets the main data path (CDDC/CDUC) NCO frequency (f\ :sub:`Carrier`) in Hz

- ``out_voltageX_i_main_nco_frequency`` Range is: :math:`−f_{DAC}/2 ≤ f_{Carrier} < +f_{DAC}/2`
- ``in_voltageX_i_main_nco_frequency`` Range is: :math:`−f_{ADC}/2 ≤ f_{Carrier} < +f_{ADC}/2`

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo 1000000000 > out_voltage0_i_main_nco_frequency
   $cat out_voltage0_i_main_nco_frequency
    1000000000

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo 300000000 > in_voltage0_i_main_nco_frequency
   $cat in_voltage0_i_main_nco_frequency
    300000000

Channel Data Path
^^^^^^^^^^^^^^^^^

What: ``[in|out]_voltageX_[i|q]_channel_nco_frequency``

Sets the channel data path (FDDC/FDUC) NCO frequency (f\ :sub:`Carrier`) in Hz

``out_voltageX_i_channel_nco_frequency`` range is:

 .. math::

    −(f_{DAC}/Main\_interpolation)/2 ≤ f_{Carrier} < +(f_{DAC}/Main\_interpolation)/2

``in_voltageX_i_channel_nco_frequency`` range is:

.. math::

   −(f_{ADC}/Main\_decimation)/2 ≤ f_{Carrier}< +(f_{ADC}/Main\_decimation)/2

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo 1000000000 > out_voltage0_i_channel_nco_frequency
   $cat out_voltage0_i_channel_nco_frequency
    1000000000

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo 300000000 > out_voltage0_i_channel_nco_frequency
   $cat out_voltage0_i_channel_nco_frequency
    300000000

NCO Phase Control
~~~~~~~~~~~~~~~~~

Main Data Path
^^^^^^^^^^^^^^

What: ``[in|out]_voltageX_[i|q]_main_nco_phase``

Sets the main data path (CDDC/CDUC) NCO phase offset in milli degrees

Range is: −180° ≤ Degrees Offset ≤ +180° (Values are in milli degrees.)

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo 66000 > out_voltage0_i_main_nco_phase
   $cat out_voltage0_i_main_nco_phase
    66000

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo -42000 > in_voltage0_i_main_nco_phase
   $cat in_voltage0_i_main_nco_phase
    -42000

Channel Data Path
^^^^^^^^^^^^^^^^^

What: ``[in|out]_voltageX_[i|q]_channel_nco_phase``

Sets the channel data path (FDDC/FDUC) NCO phase offset in milli degrees

Range is: −180° ≤ Degrees Offset ≤ +180° (Values are in milli degrees.)

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo 13123 > out_voltage0_i_channel_nco_phase
   $cat out_voltage0_i_channel_nco_phase
    13123

TX NCO Channel Digital Gain
~~~~~~~~~~~~~~~~~~~~~~~~~~~

What: ``out_voltageX_[i|q]_channel_nco_gain_scale``

The input data into each channelizer stage can be rescaled prior to
additional processing. This feature is useful in multiband applications
to prevent digital clipping when the outputs of two or more channelizer
stages are summed in the main datapath to produce a multiband band
signal.
The gain/scale is set via ``out_voltageX_[i|q]_channel_nco_gain_scale`` attribute.

Range is: :math:`0 ≤ Gain ≤ 1.999 (−∞ dB < dBGain ≤ +6.018 dB)`

.. shell::

   /sys/bus/iio/devices/iio:device2
   $echo 0.707 > out_voltage0_i_channel_nco_gain_scale
   $cat out_voltage0_i_channel_nco_gain_scale
    0.707

NCO Mixer Mode
~~~~~~~~~~~~~~

What: ``[in|out]_voltageX_[i|q]_[main|channel]_nco_mixer_mode``

Configures the NCO mixer mode for the main (CDDC/CDUC) or channel (FDDC/FDUC)
data path. The mixer mode controls how the NCO frequency is applied to the
signal.

Available modes can be read from the ``[in|out]_voltage_[main|channel]_nco_mixer_mode_available``
attribute:

* ``var_IF``: Variable IF mode (default)
* ``zero_IF``: Zero IF mode
* ``fs/4_IF``: Fs/4 IF mode
* ``test_tone``: Test tone mode

.. shell::

   /sys/bus/iio/devices/iio:device8
   $cat in_voltage_main_nco_mixer_mode_available
    var_IF zero_IF fs/4_IF test_tone
   $echo var_IF > in_voltage0_i_main_nco_mixer_mode
   $cat in_voltage0_i_main_nco_mixer_mode
    var_IF

NCO Test Tone
~~~~~~~~~~~~~

What: ``[in|out]_voltageX_[i|q]_[main|channel]_nco_test_tone_scale``

Sets the NCO test tone scale for path testing. The test tone scale controls
the amplitude of the internally generated test tone. The value is a floating
point scale factor.

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 0.5 > in_voltage0_i_main_nco_test_tone_scale
   $cat in_voltage0_i_main_nco_test_tone_scale
    0.500000000

BMEM Sample Delay
~~~~~~~~~~~~~~~~~

What: ``in_voltageX_[i|q]_[main|channel]_bmem_sample_delay``

Sets the buffer memory (BMEM) sample delay for the main (CDDC) or channel
(FDDC) data path. This delay is used to align data paths when capturing
samples to the buffer memory.

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 10 > in_voltage0_i_main_bmem_sample_delay
   $cat in_voltage0_i_main_bmem_sample_delay
    10

Sampling Mode
~~~~~~~~~~~~~

What: ``in_voltageX_[i|q]_sampling_mode``

Configures the RX channel sampling mode. Available modes can be read from
the ``in_voltage_sampling_mode_available`` attribute:

* ``random``: Random sampling mode (default)
* ``sequential``: Sequential sampling mode

.. shell::

   /sys/bus/iio/devices/iio:device8
   $cat in_voltage_sampling_mode_available
    random sequential
   $echo random > in_voltage0_i_sampling_mode
   $cat in_voltage0_i_sampling_mode
    random

Temperature Sensor
~~~~~~~~~~~~~~~~~~

What: ``in_temp0_input``, ``in_temp0_label``

The AD9088 includes an internal temperature sensor. The temperature can be
read in millidegrees Celsius via the ``in_temp0_input`` attribute. The
``in_temp0_label`` attribute provides the channel data path label.

.. shell::

   /sys/bus/iio/devices/iio:device8
   $cat in_temp0_label
    Side-A:FDDC0->CDDC0->ADC0
   $cat in_temp0_input
    53000

Calibration Data
~~~~~~~~~~~~~~~~

What: ``calibration_data``

The ``calibration_data`` attribute provides access to the device calibration
data. This can be used to save and restore calibration across power cycles.
See :ref:`calibration data management` for detailed usage.

PFILT
~~~~~

The PFILT (Programmable FIR) is a 32-tap full-rate filter sitting in the
wideband DSP stage ahead of the CDDC/CDUC mixers (UG "Transmit/Receive
Programmable Filter (PFILT)"). Each side has 2 PFILT instances and each
instance holds 4 offline coefficient banks that can be hot-swapped at
runtime via SPI or GPIO.

The filter is programmed by writing a text blob to the ``pfilt_config``
sysfs bin attribute (write-only). The full parser grammar is documented
in the kernel-doc above :c:func:`ad9088_parse_pfilt` in
``drivers/iio/trx-rf/ad9088/ad9088.c``; a summary follows.

General format
^^^^^^^^^^^^^^

Lines are processed in order. Lines starting with ``#`` are comments.
Each directive may appear once and in any order; only the first
occurrence takes effect. Unknown lines are ignored. ``dest:`` is
mandatory.

.. code:: ini

   dest: <terminal> <pfilt_sel> <bank_sel>
   mode: <imode> [<qmode>]
   gain: <ix> <iy> <qx> <qy>
   scalar_gain: <ix> <iy> <qx> <qy>
   hc_delay: <samples>
   mode_switch_en: <0|1>
   mode_switch_add_en: <0|1>
   real_data_mode_en: <0|1>
   quad_mode_en: <0|1>
   selection_mode: <direct_regmap|direct_gpio|direct_gpio1|trig_regmap|trig_gpio|trig_gpio1>
   <coeff0>
   <coeff1>
   ...
   <coeffN>

Directives
^^^^^^^^^^

**dest**
  - ``<terminal>`` — ``rx`` or ``tx``
  - ``<pfilt_sel>`` — target PFILT instance(s):
    ``pfilt_a0`` (A side, inst 0), ``pfilt_a1`` (A side, inst 1; 8T8R
    only), ``pfilt_b0``, ``pfilt_b1`` (8T8R only), ``pfilt_all`` (0xF),
    or ``pfilt_maskN`` (raw 4-bit OR; use ``pfilt_mask5`` for the
    4T4R-equivalent "all" A0|B0).
  - ``<bank_sel>`` — which of the 4 offline coefficient banks to load:
    ``bank_0..bank_3``, ``bank_all``, or ``bank_maskN``.

**mode**
  I-stream and, optionally, Q-stream filter topology (UG Table 107).
  Valid strings: ``disabled`` (0), ``real_n4`` (1, 8-tap real / sub),
  ``real_n2`` (2, 16-tap real / sub), ``matrix`` (4, full matrix with
  8-tap A/B/C/D sub-filters), ``complex_half`` (6, 16-tap direct + cross
  plus a 16-tap programmable delay line), ``real_n`` (7, 32-tap real
  filter on a single channel). Positions 3 and 5 in the mode table are
  unused (string ``undef``). Omitting ``<qmode>`` only programs the
  I-side mode.

**gain**
  Integer-dB shift gain per sub-filter, one of ``0, 6, 12, 18, 24``;
  anything else falls back to 0 dB. Maps to the UG matrix-mode diagram:
  ``ix`` = Ga (DIN1 straight), ``iy`` = Gb (DIN1 cross), ``qx`` = Gd
  (DIN2 straight), ``qy`` = Gc (DIN2 cross). ``iy``/``qy`` are only
  used in matrix mode.

**scalar_gain**
  Per-branch 6-bit fine gain, ``0..63``. Encoded per UG as
  ``code = 64 * scalarGain - 1`` so 0 → 1/64 (-36 dB) and 63 → 1.0
  (0 dB). Driver default is ``0x3f`` (1.0) for ``iy``/``qx`` before
  parsing.

**hc_delay**
  u8 delay in ADC samples used only in ``complex_half`` mode.

**mode_switch_en** / **mode_switch_add_en**
  Rx-only. Enables the averaging block ahead of the PFILT (UG
  "ADC Averaging for Receiver PFILT"). ``mode_switch_add_en`` selects
  add (1) vs subtract (0) of the two input streams before averaging.
  The noise improvement is up to 3dB.

**real_data_mode_en**
  0 = complex I/Q data stream, 1 = two independent real data streams.
  Picks between the "real data" and "complex data" connectivity
  diagrams in the UG (Figures 135/136 vs 137/138 for AD9088).

**quad_mode_en**
  Dual (0) vs quad (1) mode. Quad mode engages all four sub-filters;
  required for ``matrix`` mode on AD9088 8T8R.

**selection_mode**
  Runtime bank-selection mechanism (UG Table 108/109):

  - ``direct_regmap`` — SPI/HSCI register write picks the bank.
  - ``direct_gpio`` — GPIO[1:0] selects one of 4 banks (config 0).
  - ``direct_gpio1`` — GPIO[0] drives PFILT0, GPIO[1] drives PFILT1,
    each choosing between its own 2 banks (config 1).
  - ``trig_regmap`` / ``trig_gpio`` / ``trig_gpio1`` — the same three
    schemes, but hop on a scheduled timestamp trigger instead of taking
    effect immediately.

**Coefficient lines**
  Each line parseable as a single integer (decimal or ``0x`` hex) is
  consumed as the next u16 tap (Q1.15). Up to 32 values are accepted.
  Number of taps required depends on ``mode``:

  - ``real_n`` → 32
  - ``real_n2`` → 16 per sub-filter
  - ``real_n4`` → 8 per sub-filter
  - ``complex_half`` → 16 per arm
  - ``matrix`` → 8 per A/B/C/D sub-filter (32 total)

  Coefficient placement within the buffer is handled by the Apollo API.
  After the write the driver pulses
  :c:func:`adi_apollo_pfilt_coeff_transfer` so the offline bank becomes
  live.

Example — 32-tap real Rx PFILT into bank_0:

.. code:: ini

   dest: rx pfilt_a0 bank_0
   mode: real_n real_n
   gain: 0 0 0 0
   scalar_gain: 63 63 63 63
   selection_mode: direct_regmap
   0x0001
   0x0002
   # ... (up to 32 u16 taps)

Ready-made example blobs live in the ``iio-oscilloscope`` tree under
``filters/ad9084/`` (``pfilt_hp_rx.txt``, ``pfilt_off_rx.txt``).

CFIR
~~~~

Enable CFIR with ``[in|out]_voltage<index>_[i|q]_cfir_en``; profile selection
``[in|out]_voltage<index>_[i|q]_cfir_profile_sel`` and the configuration
``cfir_config`` (write-only).

The full parser grammar, including every directive's value set, is
documented in the kernel-doc block above :c:func:`ad9088_parse_cfilt` in
``drivers/iio/trx-rf/ad9088/ad9088.c``. A summary follows.

General format
^^^^^^^^^^^^^^

Lines are processed in order. Lines starting with ``#`` are comments.
Each directive may appear once and in any order; only the first
occurrence takes effect.

.. code:: ini

   dest: <terminal> <cfir_select> <cfir_profile> <cfir_datapath>
   gain: <dB>
   complex_scalar: <scalar_i> <scalar_q>
   bypass: <0|1>
   sparse_filt_en: <0|1>
   32taps_en: <0|1>
   coeff_transfer: <0|1>
   selection_mode: <direct_regmap|direct_gpio|trig_regmap|trig_gpio>
   enable: <0|1> <profile_1|profile_2|profile_all|profile_none>
   # then the coefficient block (see below)

Values:

* ``<terminal>`` — ``rx`` or ``tx``
* ``<cfir_select>`` — ``cfir_none``, ``cfir_a0``, ``cfir_a1``,
  ``cfir_b0``, ``cfir_b1``, ``cfir_all`` or ``cfir_maskN`` (raw 4-bit
  OR of instances)
* ``<cfir_profile>`` — ``profile_none``, ``profile_1``, ``profile_2``,
  ``profile_all``. Note the naming mismatch: strings are 1-indexed
  while the underlying enum (``ADI_APOLLO_CFIR_PROFILE_0/_1``) is
  0-indexed, so ``profile_1`` targets the first profile bank.
* ``<cfir_datapath>`` — ``datapath_none``, ``datapath_0..3``,
  ``datapath_all`` or ``datapath_maskN``. DP2/DP3 only exist in 8T8R.
* ``<dB>`` — one of ``-18, -12, -6, 0, 6, 12`` (anything else silently
  maps to 0 dB)
* ``<scalar_i>/<scalar_q>`` — u16 (Q1.15); HW defaults are
  ``0x7fff``/``0x0000``
* ``selection_mode`` — picks how profile hops are driven (SPI regmap
  vs. GPIO, direct vs. timestamp-triggered).

Normal-mode coefficient block
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

When ``sparse_filt_en`` is 0 (default), the coefficient block consists
of up to 16 ``<i> <q>`` lines (u16, decimal or ``0x``-hex):

.. code:: ini

   # <i> <q>
   0x7fff 0x0000
   0x0000 0x0000
   ...

Sparse-mode coefficient block
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The CFIR block supports a sparse mode where the 16-tap filter is
virtually expanded across a 128-sample delay line, keeping only 16
non-zero taps. This lets the filter compensate long-delay echoes (cable
reflections etc.) without extra multipliers. See the AD9084/AD9088
User Guide "Sparse CFIR Mode" section for the full hardware model.

Enable via ``sparse_filt_en: 1``. This directive **must appear before**
the coefficient block — it switches the parser to the sparse
coefficient grammar ``<i> <q> <hsel>``, where ``<hsel>`` is in 0..63
and selects the non-zero tap's source sample across the four internal
"Dstore" slices (16 samples each). Exactly 16 taps must be provided.

An optional ``sparse_mem_sel: <m0> <m1> <m2>`` directive (each 0..3)
sets the Dstore spacing on the 128-sample line:

.. code:: text

   Dstore0 offset = 0
   Dstore2 offset = 16 * (m0 + 1)
   Dstore5 offset = 16 * (m0 + m1 + 2)
   Dstore7 offset = 16 * (m0 + m1 + m2 + 3)

If omitted, existing HW / profile defaults are retained. Note that
once the Dstores are non-contiguous, hsel values 15/31/47/63 cannot be
used: the datapath needs x[k-1] alongside x[k] and those samples sit
at a Dstore boundary.

Example (sparse, stride-4 hsel across the 64-slot default delay line):

.. code:: ini

   dest: rx cfir_all profile_all datapath_all
   gain: -6
   complex_scalar: 32767 0
   bypass: 0
   sparse_filt_en: 1
   coeff_transfer: 1
   selection_mode: direct_regmap
   enable: 1 profile_1
   # <i> <q> <hsel>
   0xF726 0x03AA 0x00
   0xF29B 0xFEF1 0x04
   0x0589 0x0365 0x08
   0x0676 0x0A88 0x0C
   0x011D 0x0E33 0x10
   0x047D 0xF52C 0x14
   0x247D 0xE0D5 0x18
   0x4AAD 0xEE12 0x1C
   0x4AAD 0x11ED 0x20
   0x247D 0x1F2A 0x24
   0x047D 0x0AD3 0x28
   0x011D 0xF1CC 0x2C
   0x0676 0xF577 0x30
   0x0589 0xFC9A 0x34
   0xF29B 0x010E 0x38
   0xF726 0xFC55 0x3C

Ready-made example blobs live in the ``iio-oscilloscope`` tree under
``filters/ad9084/`` (cfir_hp_rx.txt, cfir_lp_rx.txt, cfir_lp_tx.txt).

.. shell::

   /sys/bus/iio/devices/iio:device8
   $ls | grep cfir
    cfir_config
    in_voltage0_i_cfir_en
    in_voltage0_i_cfir_profile_sel
    in_voltage1_i_cfir_en
    in_voltage1_i_cfir_profile_sel
    ...
    out_voltage0_i_cfir_en
    out_voltage0_i_cfir_profile_sel
    ...
    out_voltage3_q_cfir_en
    out_voltage3_q_cfir_profile_sel
   $echo 1 > in_voltage0_i_cfir_en
   $cat in_voltage0_i_cfir_en
    1

One main use case of CFIR is to equalize the RF carriers independent of PFILT.

Loopback
~~~~~~~~

The four loopback modes are available as channel attributes.
The value is always written to a side: A or B, so
enabling loopback for in_voltage0 will also enable for in_voltage1.

.. shell::

   /sys/bus/iio/devices/iio:device8
   $ls | grep loopback
    in_voltage0_i_loopback
    in_voltage0_q_loopback
    in_voltage1_i_loopback
    in_voltage1_q_loopback
    in_voltage2_i_loopback
    in_voltage2_q_loopback
    in_voltage3_i_loopback
    in_voltage3_q_loopback
    in_voltage_loopback_available
    loopback1_blend_available
    loopback1_blend_side_a
    loopback1_blend_side_b
   $cat in_voltage_loopback_available
    off loopback0 loopback1 loopback2 loopback3_jesd
   $echo loopback1 > in_voltage2_i_loopback
   $cat in_voltage3_q_loopback
    loopback1

If the ADC and DAC does not have the same sampling frequency, writing will
fail with -EINVAL.
Consult the User Guide for all configuration requirements before enabling the loopback.


Spectrum Sniffer
~~~~~~~~~~~~~~~~

The Spectrum Sniffer provides users information with fast indications of where
the strong and weak signals are within the digitized signal bandwidth.

The interrupt-names ``fft_done_A`` and ``fft_done_B`` maps the spectrum
sniffer interrupt for side A and B, respectively. The debug attributes for the
spectrum sniffer for each side are only probed if the respective interrupt is
present.

With the spectrum sniffer interrupts mapped, an additional iio device is probed
and the fft properties are exposed as properties and debug properties.

.. shell::

   $cd /sys/bus/iio/devices/iio:device6
   $ls
    buffer   max_threshold  mode_available  power          uevent
    buffer0  min_threshold  name            scan_elements  waiting_for_supplier
    dev      mode           of_node         subsystem

- ``buffer``/``buffer0``: Allocated buffer to store and read captured data.

- ``max_threshold``: Maximum threshold for comparison with magnitude Output
  from FFT Engine.

  | Default: ``20``
  | Range: ``0-255``

- ``min_threshold``: Minimum threshold for comparison with magnitude Output
  from FFT Engine.

  | Default: ``0``
  | Range: ``0-255``

- ``mode``: Spectrum output mode during data capture, affects both IQ and
  Magnitude modes.

  | ``normal``: Normal mode - uses averaging when alpha_factor is set.
  | ``instant``: Instantaneous/Debug mode - captures single snapshot.
  | Default: ``instant``

- ``mode_available``: Returns all valid spectrum output modes.

- ``adc_select``: Select which ADC input to use for the FFT sniffer.

  | ``adc0``: ADC 0 (available on 4T4R and 8T8R)
  | ``adc1``: ADC 1 (available on 4T4R and 8T8R)
  | ``adc2``: ADC 2 (8T8R only)
  | ``adc3``: ADC 3 (8T8R only)
  | Default: ``adc0``

- ``adc_select_available``: Returns all valid ADC selections for the device.

Feature Availability by Mode
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The following table shows which features are available in each sniffer mode:

.. list-table:: FFT Sniffer Feature Matrix
   :header-rows: 1
   :widths: 30 15 15 15 15

   * - Feature
     - Normal Mag
     - Instant Mag
     - Normal IQ
     - Instant IQ
   * - ``sort_enable``
     - ✓
     - ✓
     - ✗
     - ✗
   * - ``continuous_mode``
     - ✓
     - ✗
     - ✗
     - ✗
   * - ``alpha_factor`` (averaging)
     - ✓
     - ✗
     - ✗
     - ✗
   * - ``bottom_fft_enable``
     - ✓
     - ✓
     - ✓
     - ✓
   * - ``window_enable``
     - ✓
     - ✓
     - ✓
     - ✓
   * - ``dither_enable``
     - ✓
     - ✓
     - ✓
     - ✓
   * - ``low_power_enable``
     - ✓
     - ✓
     - ✓
     - ✓
   * - Threshold detection
     - ✓
     - ✓
     - ✗
     - ✗
   * - FFT bins output
     - 256
     - 256
     - 512
     - 512

Modes of Operation
^^^^^^^^^^^^^^^^^^

The spectrum sniffer supports four distinct modes of operation, determined by
the combination of ``mode`` setting and channel selection (IQ vs Magnitude):

**Magnitude Modes** (enable ``in_magn0_en`` channel):

1. **Normal Magnitude** (``mode=normal``): Captures magnitude spectrum with
   optional exponential averaging (when ``alpha_factor`` > 0), sorting
   (``sort_enable=1``), and continuous capture (``continuous_mode=1``).
   Best for ongoing spectrum monitoring.

2. **Instant Magnitude** (``mode=instant``): Single-shot magnitude capture
   without averaging. Best for quick snapshots of spectrum state.

**IQ Modes** (enable ``in_voltage0_i_en`` and ``in_voltage0_q_en`` channels):

3. **Normal IQ** (``mode=normal``): Captures complex I/Q FFT data. Sorting,
   continuous mode, and exponential averaging are not available in IQ mode.
   Best for detailed spectral analysis requiring phase information.

4. **Instant IQ** (``mode=instant``): Single-shot complex I/Q capture.
   Best for debug and calibration purposes.

.. note::

   The mode is automatically determined based on which channels are enabled
   in ``scan_elements/``. Enabling the magnitude channel selects magnitude
   mode, while enabling I/Q channels selects IQ mode.

IIO Channels
^^^^^^^^^^^^

The FFT sniffer exposes the following IIO channels:

- ``in_index``: FFT bin index (0-255 for real mode, 0-511 for complex mode)
- ``in_voltage0_i``: In-phase (I) FFT data for IQ mode
- ``in_voltage0_q``: Quadrature (Q) FFT data for IQ mode
- ``in_magn0``: Magnitude FFT data for magnitude mode

**Channel Scan Masks** - valid combinations:

- Index + I + Q: For IQ mode captures (``in_index_en=1``, ``in_voltage0_i_en=1``,
  ``in_voltage0_q_en=1``)
- Index + Magnitude: For magnitude mode captures (``in_index_en=1``,
  ``in_magn0_en=1``)

Data Format
^^^^^^^^^^^

**Magnitude Mode** (real FFT, 256 bins):

Each sample contains:

- Bin index (9 bits unsigned, 0-255)
- Magnitude value (9 bits unsigned)

**IQ Mode** (complex FFT, 512 bins):

Each sample contains:

- Bin index (9 bits unsigned, 0-511)
- I data (9 bits signed)
- Q data (9 bits signed)

All values are packed into 16-bit little-endian format.

Example Usage
^^^^^^^^^^^^^

**Capture Magnitude Spectrum:**

.. shell::

   # Configure for magnitude mode with sorting
   $cd /sys/bus/iio/devices/iio:device6
   $echo normal > mode
   $echo 1 > /sys/kernel/debug/iio/iio:device6/sort_enable

   # Enable magnitude channels
   $echo 1 > scan_elements/in_index_en
   $echo 1 > scan_elements/in_magn0_en

   # Configure and enable buffer
   $echo 256 > buffer0/length
   $echo 1 > buffer0/enable

   # Capture data
   $cat /dev/iio:device6 | head -c 1024 > spectrum.bin

**Capture IQ Spectrum:**

.. shell::

   # Configure for IQ mode
   $cd /sys/bus/iio/devices/iio:device6
   $echo instant > mode

   # Enable IQ channels
   $echo 1 > scan_elements/in_index_en
   $echo 1 > scan_elements/in_voltage0_i_en
   $echo 1 > scan_elements/in_voltage0_q_en

   # Configure and enable buffer
   $echo 1 > buffer0/enable

   # Capture data
   $cat /dev/iio:device6 | head -c 3072 > iq_spectrum.bin

Since the buffer length must match apollo's value, starting from
the buffer
length is set at the buffer pre-enable stage, and writing ``buffer0/length``
has no effect.


.. _apollo ffh:

Fast Frequency Hopping
~~~~~~~~~~~~~~~~~~~~~~

The NCO frequency and phase settings can be stored as a set of up-to 32
profiles, each with a 32-bit FTW and 16-bit phase offset word, to be
selectively assigned to the NCO during runtime. This allows to quickly change
(hop) the NCO frequency, known as Fast Frequency Hopping (FFH).

Tx FFH FNCO
^^^^^^^^^^^

The user configures the NCO FFH frequency by writing the index (0 to 31) to
``out_voltageX_[i|q]_ffh_fnco_index`` followed by the frequency value to
``out_voltageX_[i|q]_ffh_fnco_frequency``, for example:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > out_voltage0_i_ffh_fnco_index
   $echo $((16#20000000)) > out_voltage0_i_ffh_fnco_frequency

Select a profile by writing its index (0 to 31) to
``out_voltageX_[i|q]_ffh_fnco_select``. Write ``-1`` to disable hopping.
Register-based profile selection supports mode 1
(``ADI_APOLLO_NCO_CHAN_SEL_TRIG_REGMAP``) and mode 4
(``ADI_APOLLO_NCO_CHAN_SEL_DIRECT_REGMAP``).

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > out_voltage0_i_ffh_fnco_select

Tx FFH CNCO
^^^^^^^^^^^

The user configures the NCO FFH frequency by writing the index (0 to 15) to
``out_voltageX_[i|q]_ffh_cnco_index`` followed by the frequency value to
``out_voltageX_[i|q]_ffh_cnco_frequency``, for example:

.. code-block:: text

   /sys/bus/iio/devices/iio:device8
   $echo 1 > out_voltage0_i_ffh_cnco_index
   $echo $((16#20000000)) > out_voltage0_i_ffh_cnco_frequency

Then hop to the desired frequency writing the index to
``out_voltageX_[i|q]_ffh_cnco_select``, for example:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > out_voltage0_i_ffh_cnco_select

``out_voltageX_[i|q]_ffh_cnco_frequency`` at index 0 is equivalent to
``in_voltage0_i_main_nco_frequency``

Trigger mode
^^^^^^^^^^^^

By default, the profile will hop on the register access for the profile set call.
Other options are available and configurable with
``out_voltageX_[i|q]_ffh_fnco_mode``.

The options are:

* 0: ``ADI_APOLLO_NCO_CHAN_SEL_TRIG_AUTO``, Trigger based hopping, auto Hopping Mode.
* 1: ``ADI_APOLLO_NCO_CHAN_SEL_TRIG_REGMAP``, Trigger based hopping, scheduled Regmap.
* 2: ``ADI_APOLLO_NCO_CHAN_SEL_TRIG_GPIO``, Trigger based hopping, scheduled GPIO.
* 3: ``ADI_APOLLO_NCO_CHAN_SEL_DIRECT_GPIO``, Direct GPIO profile select, all params hop together.
* 4: ``ADI_APOLLO_NCO_CHAN_SEL_DIRECT_REGMAP``, Direct spi/hsci nco profile select, all params hop together (default).

For example:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > out_voltage0_i_ffh_fnco_mode

See :ref:`ad9088 gpio ffh` for how to trigger with GPIO.

Rx FFH FNCO
^^^^^^^^^^^

The RX path also supports Fast Frequency Hopping. The user configures the
NCO FFH frequency by writing the index (0 to 31) to
``in_voltageX_[i|q]_ffh_fnco_index`` followed by the frequency value to
``in_voltageX_[i|q]_ffh_fnco_frequency``, for example:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > in_voltage0_i_ffh_fnco_index
   $echo 500000000 > in_voltage0_i_ffh_fnco_frequency

Select an RX profile by writing its index (0 to 31) to
``in_voltageX_[i|q]_ffh_fnco_select``. Write ``-1`` to disable hopping:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > in_voltage0_i_ffh_fnco_select

The trigger mode is configured via ``in_voltageX_[i|q]_ffh_fnco_mode``.

Rx FFH CNCO
^^^^^^^^^^^

The user configures the coarse NCO FFH frequency by writing the index (0 to 15)
to ``in_voltageX_[i|q]_ffh_cnco_index`` followed by the frequency value to
``in_voltageX_[i|q]_ffh_cnco_frequency``:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > in_voltage0_i_ffh_cnco_index
   $echo 1000000000 > in_voltage0_i_ffh_cnco_frequency

Then hop to the desired frequency writing the index to
``in_voltageX_[i|q]_ffh_cnco_select``:

.. shell::

   /sys/bus/iio/devices/iio:device8
   $echo 1 > in_voltage0_i_ffh_cnco_select

The trigger mode is configured via ``in_voltageX_[i|q]_ffh_cnco_mode``.


.. _apollo bmem:

Buffer Memory (BMEM) Interface
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The AD9088 contains on-chip buffer memory (BMEM) that can be used for data
capture and playback. The driver exposes a separate IIO device for BMEM
operations, named ``ad9088-bmem`` (or with a device-specific label suffix).

**Overview:**

* 128KB SRAM per BMEM instance (32K 32-bit words)
* 8 BMEM instances in 8T8R mode (A0-A3, B0-B3), 4 in 4T4R mode (A0-A1, B0-B1)
* Supports sample delay configuration for data path alignment
* Supports frequency hopping delay profiles

**IIO Device Registration:**

The BMEM interface registers as a separate IIO device with channels corresponding
to each ADC path:

* 8T8R mode: 8 channels (0-3 for Side A, 4-7 for Side B)
* 4T4R mode: 4 channels (0-1 for Side A, 2-3 for Side B)

.. shell::

   $ls /sys/bus/iio/devices/
    iio:device8    # Main AD9088 device
    iio:device9    # BMEM device (ad9088-bmem or <label>-bmem)

**Channel Attributes:**

Each BMEM channel exposes the following sysfs attributes:

.. shell::

   $ls /sys/bus/iio/devices/iio:device9/
    buffer/
    in_voltage0_delay_hop_array
    in_voltage0_delay_hop_parity_check_en
    in_voltage0_delay_hop_sel_mode
    in_voltage0_delay_hop_trig_sclr_en
    in_voltage0_delay_sample
    in_voltage0_delay_sample_config_value
    in_voltage0_delay_sample_parity_check_en
    in_voltage0_delay_start
    in_voltage0_sampling_frequency
    ...
    scan_elements/

BMEM Channel Attributes
^^^^^^^^^^^^^^^^^^^^^^^

**Sample Delay Configuration:**

- ``in_voltageX_delay_sample``: Set the sample delay value directly. This is a
  simplified interface for setting the delay without other configuration options.

  | Range: 0-65535 (16-bit)
  | Default: 0

  .. shell::
     :no-path:

     # Set 100 sample delay on channel 0
     $echo 100 > in_voltage0_delay_sample
     $cat in_voltage0_delay_sample
      100

- ``in_voltageX_delay_sample_config_value``: Set the sample delay value through
  the full configuration structure. Updates the delay and applies parity settings.

  | Range: 0-65535 (16-bit)
  | Default: 0

- ``in_voltageX_delay_sample_parity_check_en``: Enable or disable parity checking
  for sample delay mode.

  | ``0``: Disable parity check
  | ``1``: Enable parity check (default)

**Frequency Hopping Delay Configuration:**

For fast frequency hopping applications, BMEM supports 4 delay profiles that
can be cycled through or selected via GPIO.

- ``in_voltageX_delay_hop_array``: Configure all 4 delay hop profiles at once.
  Write 4 space-separated values (one per profile).

  | Format: ``<delay0> <delay1> <delay2> <delay3>``
  | Range per value: 0-65535 (16-bit)
  | Default: ``0 0 0 0``

  .. shell::
     :no-path:

     # Set hop delay profiles: 0, 100, 200, 300
     $echo "0 100 200 300" > in_voltage0_delay_hop_array
     $cat in_voltage0_delay_hop_array
      0 100 200 300

- ``in_voltageX_delay_hop_sel_mode``: Select how hop profiles are chosen.

  | ``0``: Cycle through profiles sequentially (0→1→2→3→0...)
  | ``1``: GPIO selects next profile
  | Default: 0

- ``in_voltageX_delay_hop_trig_sclr_en``: Enable trigger mode self-clear.
  When enabled, the trigger automatically clears after activation.

  | ``0``: Disable self-clear
  | ``1``: Enable self-clear (default)

- ``in_voltageX_delay_hop_parity_check_en``: Enable or disable parity checking
  for hop delay mode.

  | ``0``: Disable parity check
  | ``1``: Enable parity check (default)

- ``in_voltageX_delay_start``: Trigger the delay operation for this channel's
  BMEM. Write ``1`` to start the delay operation. Read always returns ``0``.

  .. shell::
     :no-path:

     # Trigger delay start on channel 0
     $echo 1 > in_voltage0_delay_start

**Sampling Frequency:**

- ``in_voltageX_sampling_frequency``: Read the ADC sampling rate for this
  channel (read-only). Value is in Hz.

  .. shell::
     :no-path:

     $cat in_voltage0_sampling_frequency
      2949120000

BMEM Buffer Operations
^^^^^^^^^^^^^^^^^^^^^^

The BMEM device supports IIO buffer operations for capturing ADC samples.

**Enabling Capture:**

.. code-block:: text

   # Enable channels for capture
   $echo 1 > /sys/bus/iio/devices/iio:device9/scan_elements/in_voltage0_en
   $echo 1 > /sys/bus/iio/devices/iio:device9/scan_elements/in_voltage1_en

   # Set buffer length
   $echo 8192 > /sys/bus/iio/devices/iio:device9/buffer/length

   # Enable buffer to start capture
   $echo 1 > /sys/bus/iio/devices/iio:device9/buffer/enable

   # Read captured data
   $cat /dev/iio:device9 > captured_data.bin

   # Disable buffer
   $echo 0 > /sys/bus/iio/devices/iio:device9/buffer/enable

**Data Format:**

Captured samples are 16-bit signed values in little-endian format. When multiple
channels are enabled, samples are interleaved in channel order.

Debug system
~~~~~~~~~~~~

An additional debug interface is provided through debugfs:

.. shell::

   $cd /sys/kernel/debug/iio/iio\:device8 ; pwd
    /sys/kernel/debug/iio/iio:device8
   $ls
    api_version                 jrx_phase_adjust_calc       mcs_fg_track_cal_run
    bist_2d_eyescan_jrx         jtx_lane_drive_swing        mcs_init
    bist_prbs_error_counters_jrx jtx_lane_post_emphasis     mcs_init_cal_status
    bist_prbs_select_jrx        jtx_lane_pre_emphasis       mcs_track_cal_setup
    bist_prbs_select_jtx        mcs_bg_track_cal_freeze     mcs_track_status
    chip_version                mcs_bg_track_cal_run        misc
    clk_pwr_stat                mcs_cal_run                 pseudorandom_err_check
    die_id                      mcs_dt0_measurement         status
    direct_reg_access           mcs_dt1_measurement         temperature_status
    hsci_enable                 mcs_dt_restore              uuid

JESD204 Link Status
~~~~~~~~~~~~~~~~~~~

Get link statuses:

.. shell::
   :no-path:

   $cat status
    JRX ADI_APOLLO_LINK_A0: JESD204C Subclass=1 L=4 M=4 F=2 S=1 Np=16 CS=0 link_en=Enabled
        Lane0 status: Reset
        Lane1 status: Link is good
        Lane2 status: Reset
        Lane3 status: Link is good
        Lane4 status: Reset
        Lane5 status: Link is good
        Lane6 status: Reset
        Lane7 status: Link is good
        Lane8 status: Reset
        Lane9 status: Reset
        Lane10 status: Reset
        Lane11 status: Reset
        User status: Ready, SYSREF Phase: Locked
    JRX ADI_APOLLO_LINK_B0: JESD204C Subclass=1 L=4 M=4 F=2 S=1 Np=16 CS=0 link_en=Enabled
        Lane0 status: Reset
        Lane1 status: Link is good
        Lane2 status: Reset
        Lane3 status: Link is good
        Lane4 status: Reset
        Lane5 status: Reset
        Lane6 status: Reset
        Lane7 status: Link is good
        Lane8 status: Reset
        Lane9 status: Reset
        Lane10 status: Link is good
        Lane11 status: Reset
        User status: Ready, SYSREF Phase: Locked
    JTX ADI_APOLLO_LINK_A0: JESD204C Subclass=1 L=4 M=4 F=2 S=1 Np=16 CS=0 link_en=Enabled
        PLL locked, PHASE established, MODE valid
    JTX ADI_APOLLO_LINK_B0: JESD204C Subclass=1 L=4 M=4 F=2 S=1 Np=16 CS=0 link_en=Enabled
        PLL locked, PHASE established, MODE valid

Communication Protocol
~~~~~~~~~~~~~~~~~~~~~~

- ``hsci_enable``: Select communication protocol for register access.

  | ``0``: SPI protocol
  | ``1``: HSCI protocol (High-Speed Communication Interface)

.. shell::
   :no-path:

   $cat hsci_enable
    1
   $echo 0 > hsci_enable
   $cat hsci_enable
    0

MCS Calibration
~~~~~~~~~~~~~~~

Multi-Chip Synchronization (MCS) calibration is used for synchronizing multiple
AD9088 devices to achieve ±10ps alignment accuracy. The MCS flow uses BSYNC
Time-of-Flight (ToF) measurements to compensate for path delays between the
ADF4030 precision synchronizer and each Apollo device.

MCS calibration is performed automatically by the driver during initialization
when the ``io-channels`` property with ``bsync`` and ``clk`` channel references
are defined in the Apollo device tree node:

.. code:: dts

   trx0_ad9084: ad9088@0 {
       compatible = "adi,ad9088";
       /* ... other properties ... */
       io-channels = <&adf4030 5>, <&adf4382 0>;
       io-channel-names = "bsync", "clk";

       /* Optional: TDC decimation rate (default: 1023) */
       adi,mcs-track-decimation = /bits/ 16 <1023>;
   };

**Automatic MCS Flow (per UG-2300):**

When io-channels are configured, the driver automatically performs:

1. **BSYNC Time-of-Flight Measurement**: Measures round-trip path delay between
   ADF4030 and Apollo using delta-T0 and delta-T1 measurements.

2. **Path Delay Compensation**: Calculates and applies negative phase offset to
   the ADF4030 output channel to compensate for cable and PCB trace delays.

3. **MCS Init Calibration**: Aligns internal SYSREF to external SYSREF within
   ±0.4 clock cycles. The driver validates the calibration and returns an error
   if alignment fails.

4. **Tracking Calibration Setup**: Configures the TDC decimation rate (from
   device tree or default 1023) and enables tracking.

5. **ADF4382 Auto-Align**: Enables the ADF4382's automatic phase alignment
   feature for continuous synchronization.

6. **Foreground Tracking Calibration**: Runs initial tracking calibration to
   establish baseline phase correction values.

7. **Background Tracking Calibration**: Starts continuous background tracking
   to maintain synchronization over time and temperature.

.. note::

   **Dual Clock Mode Limitation**: MCS tracking calibration is only supported
   in single clock mode due to hardware limitations. In dual clock mode, the
   driver performs MCS init calibration for both A-side and B-side, but skips
   tracking calibration.

**Driver Validation and Warnings:**

The driver performs several validation checks during MCS calibration:

- **MCS Init Cal Failure**: If init calibration fails (SYSREF not locked or
  alignment outside tolerance), the driver returns an error and stops the
  JESD204 state machine.

- **Trigger Phase Margin**: Warns if trigger phase is outside 25%-75% of the
  SYSREF period, which may cause ±1 cycle latency jitter.

- **Path Delay Sanity Check**: Warns if calculated path delay is very small
  (<5% of period) or near maximum (>45% of period), indicating potential
  hardware issues.

For manual control or debugging, MCS calibration attributes are also available
through debugfs.

**Available debugfs attributes:**

.. shell::
   :no-path:

   $ls /sys/kernel/debug/iio/iio:device8/mcs_*
    mcs_bg_track_cal_freeze  mcs_dt1_measurement    mcs_init
    mcs_bg_track_cal_run     mcs_dt_restore         mcs_init_cal_status
    mcs_cal_run              mcs_fg_track_cal_run   mcs_track_cal_setup
    mcs_dt0_measurement      mcs_track_cal_validate mcs_track_status

**Delta-T Measurement:**

- ``mcs_dt0_measurement``: Trigger delta-T0 measurement. Write ``1`` to run.
  Read returns the measured delta-T value in picoseconds.

- ``mcs_dt1_measurement``: Trigger delta-T1 measurement. Write ``1`` to run.
  Read returns the measured delta-T value in picoseconds.

- ``mcs_dt_restore``: Restore delta-T measurement. Write ``1`` to restore.

**Initial Calibration:**

- ``mcs_init``: Initialize MCS calibration. Write ``1`` to setup.

- ``mcs_cal_run``: Run MCS initial calibration. Write ``1`` to execute.
  Read returns ``Passed`` or ``Failed`` based on calibration status.

- ``mcs_init_cal_status``: Read-only. Returns detailed initial calibration
  status including per-side ADC and phase correction results.

**Tracking Calibration:**

- ``mcs_track_cal_setup``: Setup tracking calibration. Write ``1`` to configure.

- ``mcs_fg_track_cal_run``: Run foreground tracking calibration. Write ``1`` to
  execute. Foreground calibration runs once and blocks until complete.

- ``mcs_bg_track_cal_run``: Control background tracking calibration.
  Write ``1`` to start, ``0`` to abort. Read returns current run state.

- ``mcs_bg_track_cal_freeze``: Freeze/unfreeze background tracking calibration.
  Write ``1`` to freeze, ``0`` to unfreeze. Read returns current freeze state.
  Only valid when background tracking is running.

- ``mcs_track_status``: Read-only. Returns tracking calibration status including
  iteration count, phase errors, and per-ADC correction values.

- ``mcs_track_cal_validate``: Read-only. Validates that MCS tracking calibration
  values in Apollo firmware match the ADF4382 hardware bleed current values.
  Use this to verify that tracking calibration is maintaining synchronization.

  .. shell::
     :no-path:

     $cat mcs_track_cal_validate
      MCS Tracking Cal Validation:
        ADF4382 HW:  bleed_pol=0 coarse=5 fine=128
        Apollo FW:   bleed_pol=0 coarse=5 fine=128
        Status:      SYNCHRONIZED

  If values don't match, check for hardware issues or tracking calibration faults.

**Manual MCS Calibration Sequence:**

When MCS is not automatically configured via device tree io-channels, the full
MCS calibration sequence requires coordination between the Apollo device, the
ADF4030 SYSREF generator, and the ADF4382 clock source. The sequence involves
delta-T measurements to calculate path delay and phase compensation.

.. warning::

   The BSYNC signal direction must be carefully managed to avoid bus contention.
   Both Apollo and ADF4030 can drive this signal. The ``apollo_sysref_X_output_enable``
   attribute controls the direction: when enabled (1), ADF4030 drives BSYNC to Apollo;
   when disabled (0), Apollo drives BSYNC back to ADF4030 for the return path
   measurement. Failure to sequence this correctly may result in signal contention
   and incorrect measurements.

The following example shows the complete MCS sequence for a single Apollo device
(device index 0). In a multi-device system, repeat this sequence for each device.

.. code:: shell

   # Set paths for Apollo, ADF4030, and ADF4382
   APOLLO=/sys/kernel/debug/iio/iio:deviceX
   ADF4030=/sys/bus/iio/devices/iio:deviceY
   ADF4382=/sys/bus/iio/devices/iio:deviceZ

   # Step 1: Enable SYSREF output and initialize MCS
   echo 1 > $ADF4030/apollo_sysref_0_output_enable
   echo 1 > $APOLLO/mcs_init

   # Step 2: Delta-T0 measurement (with SYSREF enabled)
   echo 1 > $APOLLO/mcs_dt0_measurement
   apollo_delta_t0=$(cat $APOLLO/mcs_dt0_measurement)
   adf4030_delta_t0=$(cat $ADF4030/apollo_sysref_0_phase)

   # Step 3: Disable SYSREF output for Delta-T1 measurement
   echo 0 > $ADF4030/apollo_sysref_0_output_enable

   # Step 4: Delta-T1 measurement (Apollo driving BSYNC back to ADF4030)
   echo 1 > $APOLLO/mcs_dt1_measurement
   apollo_delta_t1=$(cat $APOLLO/mcs_dt1_measurement)
   adf4030_delta_t1=$(cat $ADF4030/apollo_sysref_0_phase)

   # Step 5: Restore delta-T state
   echo 1 > $APOLLO/mcs_dt_restore

   # Step 6: Calculate path delay (values in femtoseconds)
   # bsync_period = 1e15 / sysref_frequency
   # calc_delay = (adf4030_delta_t0 - adf4030_delta_t1) - (apollo_delta_t1 - apollo_delta_t0)
   # round_trip_delay = (calc_delay + bsync_period) % bsync_period
   # path_delay = round_trip_delay / 2

   # Step 7: Re-enable SYSREF and apply phase compensation
   echo 1 > $ADF4030/apollo_sysref_0_output_enable
   echo -$path_delay > $ADF4030/apollo_sysref_0_phase

   # Step 8: Run MCS initial calibration
   echo 1 > $APOLLO/mcs_cal_run
   cat $APOLLO/mcs_cal_run  # Should show "Passed"

   # Step 9: Setup tracking calibration (single clock mode only)
   echo 1 > $APOLLO/mcs_track_cal_setup

   # Step 10: Enable ADF4382 auto-align for automatic phase adjustment
   # Note: No explicit phase value is set - auto-align handles this automatically
   echo 1 > $ADF4382/out_altvoltage0_en_auto_align

   # Step 11: Run foreground tracking calibration, then start background tracking
   echo 1 > $APOLLO/mcs_fg_track_cal_run
   echo 1 > $APOLLO/mcs_bg_track_cal_run

   # Step 12: Verify calibration status
   cat $APOLLO/mcs_init_cal_status
   cat $APOLLO/mcs_track_status

   # Step 13: (Optional) Validate tracking cal synchronicity
   cat $APOLLO/mcs_track_cal_validate

**Checking Calibration Status:**

.. shell::
   :no-path:

   $cat mcs_init_cal_status
   $cat mcs_track_status

**Stopping Background Tracking Calibration:**

.. shell::
   :no-path:

   $echo 0 > mcs_bg_track_cal_run

Device Information
~~~~~~~~~~~~~~~~~~

Attributes for reading device identification and version information.

- ``api_version``: Read the Apollo API version.

  .. shell::
     :no-path:

     $cat api_version
      1.10.0

- ``chip_version``: Read chip version, revision, and grade.

  .. shell::
     :no-path:

     $cat chip_version
      AD9084 Rev. 4 Grade 3

- ``die_id``: Read the die identification number.

  .. shell::
     :no-path:

     $cat die_id
      DieID 9

- ``uuid``: Read the unique device identifier (128-bit).

  .. shell::
     :no-path:

     $cat uuid
      334d0b28248a328c8e4abc27eb592153

Temperature Monitoring
~~~~~~~~~~~~~~~~~~~~~~

- ``temperature_status``: Read detailed temperature measurements from all
  on-chip thermal sensors.

  .. shell::
     :no-path:

     $cat temperature_status
      TMU (deg C): serdes_pll=47 mpu_a=52 mpu_b=53 adc_a=58 clk_a=51 adc_b=61 clk_b=53 clk_c=51 (avg: 53, avg mask: 0x01fe)

  The output shows temperatures in degrees Celsius for:

  * ``serdes_pll``: SERDES PLL temperature
  * ``mpu_a/mpu_b``: Microprocessor unit A/B temperatures
  * ``adc_a/adc_b``: ADC A/B temperatures
  * ``clk_a/clk_b/clk_c``: Clock domain temperatures
  * ``avg``: Averaged temperature
  * ``avg mask``: Bitmask indicating which sensors are included in the average

Clock Power Status
~~~~~~~~~~~~~~~~~~

- ``clk_pwr_stat``: Read clock input power detection status.

  .. shell::
     :no-path:

     $cat clk_pwr_stat
      Clock input power detection A: GOOD
      Clock input power detection B: UNUSED

  Status values: ``GOOD``, ``UNUSED``, or power-related status indicators.

JESD204 BIST (Built-In Self-Test)
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

The BIST subsystem provides PRBS (Pseudo-Random Binary Sequence) testing
for JESD204 link integrity verification.

**PRBS Pattern Selection:**

- ``bist_prbs_select_jrx``: Select PRBS pattern for JRX (receive) testing.
  Write the PRBS polynomial order to enable, or 0 to disable.

  | ``0``: Disable PRBS checker
  | ``7``: PRBS7 pattern
  | ``9``: PRBS9 pattern
  | ``15``: PRBS15 pattern
  | ``31``: PRBS31 pattern

  .. shell::
     :no-path:

     # Enable PRBS7 checker
     $echo 7 > bist_prbs_select_jrx
     # Disable PRBS checker
     $echo 0 > bist_prbs_select_jrx

- ``bist_prbs_select_jtx``: Select PRBS pattern for JTX (transmit) testing.
  Write the PRBS polynomial order to enable, or 0 to disable.

  | ``0``: Disable PRBS generator
  | ``7``: PRBS7 pattern
  | ``9``: PRBS9 pattern
  | ``15``: PRBS15 pattern
  | ``31``: PRBS31 pattern

  .. shell::
     :no-path:

     # Enable PRBS31 generator
     $echo 31 > bist_prbs_select_jtx

**PRBS Error Counters:**

- ``bist_prbs_error_counters_jrx``: Read PRBS error counters for all JRX lanes.
  Shows errors/total for each active lane. Read-only.

  .. shell::
     :no-path:

     $cat bist_prbs_error_counters_jrx
      A: lane-5 0/0
      A: lane-1 0/0
      A: lane-3 0/0
      A: lane-7 0/0
      B: lane-1 0/0
      B: lane-7 0/0
      B: lane-10 0/0
      B: lane-3 0/0

**JESD Eye Scan:**

- ``bist_2d_eyescan_jrx``: Trigger a 2D eye scan for JRX SERDES lanes.
  Write lane parameters to initiate the scan; read returns eye diagram data.

  Write format: ``<lane> [prbs] [duration_ms]``

  | ``lane``: Physical lane number (0-23, where 0-11 is side A, 12-23 is side B)
  | ``prbs``: PRBS pattern (7, 9, 15, or 31). Default: 7
  | ``duration_ms``: Measurement duration in milliseconds. Default: 10

  .. shell::
     :no-path:

     # Scan lane 1 with PRBS7
     $echo 1 > bist_2d_eyescan_jrx
     # Scan lane 5 with PRBS31 and 100ms duration
     $echo "5 31 100" > bist_2d_eyescan_jrx
     $cat bist_2d_eyescan_jrx
      # lane 5 spo_steps 16 rate 24750000 spo_left 12 spo_right 12 version 1
      -16,100,-100
      -15,104,-104
      ...

JTX Lane Configuration
~~~~~~~~~~~~~~~~~~~~~~

Configure JESD204 transmit lane signal integrity parameters. Each attribute
takes three space-separated values: ``<link_side_mask> <lane> <value>``.

**Link side mask values:**

| ``1``: Side A only (ADI_APOLLO_LINK_SIDE_A)
| ``4``: Side B only (ADI_APOLLO_LINK_SIDE_B)
| ``5``: Both sides (ADI_APOLLO_LINK_SIDE_ALL)

**Lane number:** Physical lane index 0-11 (per side).

- ``jtx_lane_drive_swing``: Set the output drive swing level for JTX lanes.

  | ``0``: 1000 mV swing (ADI_APOLLO_SER_SWING_1000)
  | ``1``: 850 mV swing (ADI_APOLLO_SER_SWING_850)
  | ``2``: 750 mV swing (ADI_APOLLO_SER_SWING_750)
  | ``3``: 500 mV swing (ADI_APOLLO_SER_SWING_500)

  .. shell::
     :no-path:

     # Set lane 3 on both sides to 850mV swing
     $echo "5 3 1" > jtx_lane_drive_swing

- ``jtx_lane_pre_emphasis``: Set pre-emphasis for JTX lanes to compensate
  for high-frequency signal loss.

  | ``0``: 0 dB pre-emphasis (ADI_APOLLO_SER_PRE_EMP_0DB)
  | ``1``: 3 dB pre-emphasis (ADI_APOLLO_SER_PRE_EMP_3DB)
  | ``2``: 6 dB pre-emphasis (ADI_APOLLO_SER_PRE_EMP_6DB)

  .. shell::
     :no-path:

     # Set lane 5 on side A to 3dB pre-emphasis
     $echo "1 5 1" > jtx_lane_pre_emphasis

- ``jtx_lane_post_emphasis``: Set post-emphasis (de-emphasis) for JTX lanes.

  | ``0``: 0 dB post-emphasis (ADI_APOLLO_SER_POST_EMP_0DB)
  | ``1``: 3 dB post-emphasis (ADI_APOLLO_SER_POST_EMP_3DB)
  | ``2``: 6 dB post-emphasis (ADI_APOLLO_SER_POST_EMP_6DB)
  | ``3``: 9 dB post-emphasis (ADI_APOLLO_SER_POST_EMP_9DB)
  | ``4``: 12 dB post-emphasis (ADI_APOLLO_SER_POST_EMP_12DB)

  .. shell::
     :no-path:

     # Set lane 7 on side B to 6dB post-emphasis
     $echo "4 7 2" > jtx_lane_post_emphasis

JRX Phase Adjustment
~~~~~~~~~~~~~~~~~~~~

- ``jrx_phase_adjust_calc``: Trigger JRX phase adjustment calculation for
  JESD204 link synchronization. Write any value to trigger calculation;
  read returns the calculated phase adjustment value.

Pseudorandom Error Check
~~~~~~~~~~~~~~~~~~~~~~~~

- ``pseudorandom_err_check``: Read the pseudorandom number (PN) sequence
  checker status for all digital channels. Used to verify data path integrity.

  .. shell::
     :no-path:

     $cat pseudorandom_err_check
      CH0 : PN9 : Out of Sync : PN Error
      CH1 : PN9 : Out of Sync : PN Error
      CH2 : PN9 : Out of Sync : PN Error
      CH3 : PN9 : Out of Sync : PN Error
      CH4 : PN9 : Out of Sync : PN Error
      CH5 : PN9 : Out of Sync : PN Error
      CH6 : PN9 : Out of Sync : PN Error
      CH7 : PN9 : Out of Sync : PN Error
      CH8 : UNDEF : In Sync : PN Error
      CH9 : UNDEF : In Sync : PN Error
      CH10 : UNDEF : In Sync : PN Error
      CH11 : UNDEF : In Sync : PN Error
      CH12 : UNDEF : In Sync : PN Error
      CH13 : UNDEF : In Sync : PN Error
      CH14 : UNDEF : In Sync : PN Error
      CH15 : UNDEF : In Sync : PN Error
      CH16 : UNDEF : In Sync : PN Error

  Each line shows:

  * Channel number (CHx)
  * PN sequence type (PN9, PN23, UNDEF, etc.)
  * Sync status (In Sync / Out of Sync)
  * Error status (PN Error / OK)

Miscellaneous
~~~~~~~~~~~~~

- ``misc``: General-purpose miscellaneous register for debug operations.

- ``direct_reg_access``: Standard IIO debugfs attribute for direct SPI
  register read/write access. Useful for low-level debugging.

  .. shell::
     :no-path:

     # Read register 0xF0
     $echo 0xF0 > direct_reg_access
     $cat direct_reg_access
      0xF0


.. _calibration data management:

Calibration Data Management
~~~~~~~~~~~~~~~~~~~~~~~~~~~

The AD9088 driver provides a comprehensive calibration data management system that allows you to save and restore device calibration across power cycles. This significantly reduces boot time and maintains consistent performance.

Calibration Data Components
^^^^^^^^^^^^^^^^^^^^^^^^^^^

The calibration system saves the following data:

* **ADC Calibration**: Sequential and random mode calibration for all ADCs
* **SERDES RX Calibration**: Calibration for all SERDES RX 12-packs
* **Clock Conditioning Calibration**: Clock conditioning calibration for both sides

File Format
^^^^^^^^^^^

Calibration data is stored in a structured binary format with:

* **Magic Number**: ``0x41443930`` ("AD90") for file identification
* **Version**: Format version (currently 2)
* **Device Metadata**: Chip ID (AD9084/AD9088) and configuration (4T4R/8T8R)
* **Section Headers**: Offsets and sizes for each calibration component
* **CRC32 Checksum**: Data integrity validation

Automatic Calibration Load
^^^^^^^^^^^^^^^^^^^^^^^^^^

For automatic calibration restore during driver probe, add the calibration
firmware property to your device tree:

.. code:: dts

   &spi0 {
       trx0_ad9084: ad9088@ {
           compatible = "adi,ad9088";
           reg = <0>;
           spi-max-frequency = <10000000>;

           /* Automatically load calibration data at boot */
           adi,device-calibration-data-name = "ad9088_cal.bin";

           /* ... other properties ... */
       };
   };

When this property is present, the driver will:

1. Request the firmware file from ``/lib/firmware/`` during probe
2. Validate the calibration data
3. Restore calibration to hardware
4. Continue with normal device initialization

If the property is not present, the driver performs normal initialization with full calibration.

.. important::

   * The calibration file must be placed in ``/lib/firmware/`` before boot
   * If the file is missing or invalid, driver probe will fail
   * Calibration data is loaded after firmware but before other HW configuration
   * Calibration data must match the device (same chip ID and configuration)


.. _ad9088 fast-boot:

Fast Boot
^^^^^^^^^

Fast boot stores a previous calibration data to use in subsequent reboots or
driver probes.

Capture Calibration
"""""""""""""""""""

#. Probe the driver without calibration restore:

   .. attention::

      Make sure your device tree does not set ``adi,device-calibration-data-name``,
      this enable the calibration restore.

   .. shell::
      :no-path:

      # Device boots and performs full calibration
        ...
        [time] ad9088 spi1.0: JESD TX (JRX Deframer Link A0): SERDES JRx cal Rate 20625000 kBps via INIT_CAL ...
        [time] ad9088 spi1.0: JESD TX (JRX Deframer Link B0): SERDES JRx cal Rate 20625000 kBps via INIT_CAL ...
        ...

#. Go to the correct device by name:

   .. shell::

      $ cd $(grep -l "axi-ad9084-rx-hpc" /sys/bus/iio/devices/iio:device*/name | sed 's/name$//')

#. Save calibration data:

   .. shell::

      /sys/bus/iio/devices/iio:device8/
      $ cat calibration_data > /lib/firmware/ad9088_cal.bin
      # Verify dmesg
      $ dmesg | grep -i 'calibration data saved'
        [time] ad9088 spi1.0: Calibration data saved: 60692 bytes (ADC: 58624, SERDES RX: 1760, Clk Cond: 240)
      # Verify the size (50K ~ 200K)
      $ ls -lh /lib/firmware/ad9088_cal.bin
        -rw-r--r-- 1 root root 60K May  7 13:36 /lib/firmware/ad9088_cal.bin

#. Test restore (optional):

   .. shell::

      /sys/bus/iio/devices/iio:device8/
      $ cat /lib/firmware/ad9088_cal.bin > calibration_data
      $ dmesg | grep -i 'calibration data restored'
        [time] ad9088 spi0.0: Calibration data restored successfully

Use stored calibration data
"""""""""""""""""""""""""""

#. Update device tree to restore the calibration data on probe:

   .. code:: dts

      trx0_ad9084: ad9084@0 {
          // ...
          /* Fast boot */
          adi,device-calibration-data-name = "ad9088_cal.bin";
      }

#. Rebuild and deploy the updated device tree.

On subsequent boots or probes with the device tree property configured, the
driver will:

* Load ``/lib/firmware/ad9088_cal.bin``
* Restore the calibration data to hardware

This allows the device driver to probe in ~15 seconds, instead of ~80 seconds.

Calibration Dump Tool
^^^^^^^^^^^^^^^^^^^^^

A utility ``ad9088_cal_dump`` is provided for inspecting calibration files:

.. shell::

   ~/linux
   $ cd tools/iio
   $ make
   $ ./ad9088_cal_dump /lib/firmware/ad9088_cal.bin
     File: ad9088_cal.bin
     Size: 60692 bytes

     === CRC Validation ===

     Stored CRC:     0x142DCCB7
     Calculated CRC: 0x142DCCB7
     Status:         [OK]

     === AD9088 Calibration Data Header ===

     Magic Number:        0x41443930 ('09DA') [OK]
     Version:             2 [OK]
     Chip ID:             0x000F (Unknown)
     Configuration:       4T4R (4 TX, 4 RX)
     Number of ADCs:      4
     Number of SERDES RX: 2
     Number of Clk Cond:  2

     === Calibration Sections ===

     ADC Calibration:
       Offset: 0x00000040 (64 bytes)
       Size:   0x0000E500 (58624 bytes)
       Per Mode: 29312 bytes
       Per ADC:  7328 bytes

   [ ... ]

The tool inspects:

* File size and CRC validation status
* Header information (magic, version, chip ID, configuration)
* Section offsets and sizes
* Data preview (first 16 bytes of each section)
* Warnings for uninitialized or corrupted data

Error Handling
^^^^^^^^^^^^^^

Common Errors
"""""""""""""

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Error
     - Cause
     - Solution
   * - Invalid magic
     - Wrong file format
     - Use file saved by this driver
   * - Version mismatch
     - Incompatible format version
     - Re-save calibration with current driver
   * - Chip ID mismatch
     - File from different device
     - Use calibration from same chip type
   * - Config mismatch
     - 4T4R vs 8T8R mismatch
     - Use calibration from same device config
   * - CRC error
     - File corruption
     - Re-save calibration data
   * - Size mismatch
     - Truncated file
     - Check file was completely written

Debugging
"""""""""

Enable kernel debug messages:

.. shell::
   :no-path:

   $echo 8 > /proc/sys/kernel/printk
   $echo 'file ad9088_cal.c +p' > /sys/kernel/debug/dynamic_debug/control
   $dmesg | grep -i "calibration\|ad9088"

Successful save output:

.. code:: text

   ad9088 spi1.0: Saving calibration data...
   ad9088 spi1.0: SERDES JRX enabled mask: 0x0003
   ad9088 spi1.0: Freezing ADC background calibration...
   ad9088 spi1.0: Freezing SERDES JRX background calibration (mask: 0x0003)...
   ad9088 spi1.0: Updating calibration data CRC...
   ad9088 spi1.0: CRC update status: 0
   ad9088 spi1.0: Reading ADC calibration data...
   ad9088 spi1.0: Unfreezing ADC background calibration...
   ad9088 spi1.0: Unfreezing SERDES JRX background calibration...
   ad9088 spi1.0: Reading SERDES RX calibration data...
   ad9088 spi1.0: Reading clock conditioning calibration data...
   ad9088 spi1.0: Calibration data saved: 60708 bytes (ADC: 58624, SERDES RX: 1760, Clk Cond: 240)

Successful restore output:

.. code:: text

   ad9088 spi1.0: Starting calibration restore: 60708 bytes expected
   ad9088 spi1.0: All calibration data received, restoring...
   ad9088 spi1.0: Restoring calibration data...
   ad9088 spi1.0: SERDES JRX enabled mask: 0x0003
   ad9088 spi1.0: Restoring ADC calibration data...
   ad9088 spi1.0: Restoring SERDES RX calibration data...
   ad9088 spi1.0: Restoring clock conditioning calibration data...
   ad9088 spi1.0: Calibration data restored successfully

Best Practices
^^^^^^^^^^^^^^

1. **Verify Saved Data**: Always verify the saved file can be restored before
   relying on it in production

2. **Temperature Considerations**: Calibration data is temperature-dependent:

   * Save calibration at operating temperature
   * Re-calibrate if temperature changes significantly
   * Consider separate calibration files for different temperature ranges

3. **Version Control**: Track calibration data with device information:

   .. shell::
      :no-path:

      $echo "Chip ID: $(dmesg | grep AD9088 | grep 'Chip ID')" > /lib/firmware/ad9088_cal.txt
      $echo "Date: $(date)" >> /lib/firmware/ad9088_cal.txt
      $echo "Config: $(dmesg | grep 'is_8t8r')" >> /lib/firmware/ad9088_cal.txt

Security Considerations
^^^^^^^^^^^^^^^^^^^^^^^

* The ``calibration_data`` sysfs attribute has 0600 permissions (root read/write only)
* Calibration data is device-specific and cannot be shared between different chip instances
* CRC32 validation ensures data integrity
* No sensitive information is stored in calibration data

Saving Calibration Data
~~~~~~~~~~~~~~~~~~~~~~~

After device initialization and calibration, save the calibration data:

.. shell::
   :no-path:

   $cat /sys/bus/iio/devices/iio:device8/calibration_data > /lib/firmware/ad9088_cal.bin
   $ls -lh /lib/firmware/ad9088_cal.bin
    -rw-r--r-- 1 root root 100K Feb 11 15:30 /lib/firmware/ad9088_cal.bin

The save operation:

1. Freezes ADC and SERDES background calibration
2. Updates firmware CRC
3. Reads all calibration data (ADC, SERDES RX, Clock Conditioning)
4. Builds binary file with header and CRC32
5. Unfreezes background calibration

Restoring Calibration Data
~~~~~~~~~~~~~~~~~~~~~~~~~~

To manually restore calibration data:

.. shell::
   :no-path:

   $cat /lib/firmware/ad9088_cal.bin > /sys/bus/iio/devices/iio:device8/calibration_data

The restore operation validates:

* Magic number and file format version
* Chip ID matches current device
* Device configuration (4T4R/8T8R) matches
* CRC32 integrity

.. note::

   Large calibration files are automatically handled via multi-write accumulation
   (kernel typically splits large writes into 4KB chunks).

Troubleshooting
---------------

Debugfs Attributes
~~~~~~~~~~~~~~~~~~

Advanced configuration is available through debugfs. These attributes allow
fine-tuning of the FFT sniffer behavior and are primarily intended for
debugging and development.

.. shell::

   $cd /sys/kernel/debug/iio/iio:device6
   $ls
    adc                   direct_reg_access  min_threshold
    adc_sampling_rate_Hz  dither_enable      real_mode
    alpha_factor          fft_enable_sel     run_fft_engine_background
    bottom_fft_enable     fft_hold_sel       sort_enable
    continuous_mode       low_power_enable   window_enable
    delay_capture_ms      max_threshold

**Initialization Parameters:**

- ``adc``: ADC to configure and use for FFT capture. This is a bitmask value.

  | Default: ``ADI_APOLLO_ADC_0``

- ``fft_hold_sel``: Control the Sniffer ``fft_hold`` bit by SPI operation
  (via API function) or GPIO to hold overwriting of data to registers.

  | ``0``: Select GPIO control.
  | ``1``: Select registers control.
  | Default: ``0``

- ``fft_enable_sel``: Control the Sniffer ``fft_enable`` bit by SPI operation
  (via API function) or GPIO to enable the FFT Engine.

  | ``0``: Select GPIO control.
  | ``1``: Select registers control.
  | Default: ``1``

- ``real_mode``: Select between real and complex FFT operation.

  | ``0``: Select Complex FFT. Pair of converters used for I and Q sampling.
  | ``1``: Select Real FFT.
  | Default: ``0``

- ``max_threshold``: Maximum threshold for comparison with magnitude output
  from FFT Engine. Same as the device property.

  | Default: ``255``
  | Range: ``0-255``

- ``min_threshold``: Minimum threshold for comparison with magnitude Output
  from FFT Engine.

  | Default: ``0``
  | Range: ``0-255``

**FFT Processing Parameters:**

- ``sort_enable``: Incoming magnitude data is sorted from least to greatest
  before it is stored. When sorting is disabled, magnitude data is left
  unsorted and is ordered by its bin number. Sorting is only available in
  magnitude mode.

  | ``0``: Disable.
  | ``1``: Enable.
  | Default: ``1``

- ``continuous_mode``: In continuous mode, the sniffer continuously stores new
  data, guaranteeing that the latest data is stored. In single mode data is
  only stored once between the time that ``fft_hold`` is set to low, and the
  data is obtained. Hence, the user may miss critical data during this period
  in single mode. Continuous mode is only supported in magnitude mode.

  | ``0``: Single mode.
  | ``1``: Continuous mode.
  | Default: ``0``

- ``bottom_fft_enable``: Each sniffer instance has one top and one bottom FFT
  engine that are 50% overlapped and compute in parallel. With this feature,
  the top and bottom FFT engine results are averaged and assist in avoiding
  critical time domain events

  | ``0``: Disable.
  | ``1``: Enable.
  | Default: ``0``

- ``window_enable``: A hard-coded frequency domain Hamming window is applied to
  and is optimized for narrow spectral peaks to optimize the resolution
  bandwidth. in I/Q output mode, windowing will deemphasize data towards the
  edges of the 512-bin spectrum boundary, and thus the threshold may not be
  reached resulting in data not being captured.

  | ``0``: Disable.
  | ``1``: Enable.
  | Default: ``1``

- ``low_power_enable``: Low power mode disables continuous mode and exponential
  averaging. The expected power savings for this mode is 600mW.

  | ``0``: Disable.
  | ``1``: Enable.
  | Default: ``1``

- ``dither_enable``: Dither is added to input samples to reduce spurs across
  the spectrum.

  | ``0``: Disable.
  | ``1``: Enable.
  | Default: ``1``

**Averaging and Signal Processing:**

- ``alpha_factor``: Exponential averaging is enabled by setting the
  alpha_factor between 1 and 8 and disabled when set to 0. The alpha factor
  sets :math:`\alpha` in the equation
  :math:`y[n] = 2^{-\alpha}x[n]+(1-2^{-\alpha}y[n-1])`
  and directly controls the weight of the previous sample. The average is reset
  to zero when data is stored or if FFT computation is stopped. Exponential
  averaging is only available in single mode and magnitude mode.

  | ``0``: Disable.
  | ``1-8``: Enable with specified alpha value.
  | Default: ``0``

**Capture Control:**

- ``run_fft_engine_background``: Set to 1 for GPIO control, to skip writing
  the ``fft_enable`` register.

  | ``0``: Disable.
  | ``1``: Enable.
  | Default: ``0``

- ``delay_capture_ms``: Delay capture by an amount of time.

  | Default: ``100``
  | Unit: ``ms``

- ``adc_sampling_rate_Hz``: Read the ADC sampling rate (read-only).

The acquired data is pushed to the device's IIO buffer.

More Information
----------------

Interrelated Device Drivers
~~~~~~~~~~~~~~~~~~~~~~~~~~~

These are drivers that are connected to or is a dependency of ``ad9088.c``.

* :dokuwiki:`JESD204 (FSM) Interface Linux Kernel Framework <resources/tools-software/linux-drivers/jesd204/jesd204-fsm-framework>`
* :dokuwiki:`JESD204 Interface Framework <resources/fpga/peripherals/jesd204>`

* :ref:`axi-aion-trig` - FPGA trigger IP for BSYNC ToF synchronization
* :ref:`axi-hsci` - High-speed communication interface for register access
* :ref:`adf4382` - Wideband synthesizer (sampling clock source)
* :ref:`adf4030` - Precision synchronizer for BSYNC generation
* :ref:`hmc7044` - Clock distribution
* :ref:`ltc6952` - Clock distribution

* Transport Layer Receive AXI-ADC driver

  * Sources:

    * :git+linux:`main:drivers/iio/adc/cf_axi_adc_core.c`
    * :git+linux:`main:drivers/iio/adc/cf_axi_adc_ring_stream.c`
    * :git+linux:`main:drivers/iio/adc/cf_axi_adc.h`

  * Documentation:

    * :dokuwiki:`AXI ADC HDL Linux Driver <resources/tools-software/linux-drivers/iio-adc/axi-adc-hdl>`

* Transport Layer Transmit AXI-DAC / DDS driver

  * Sources:

    * :git+linux:`main:drivers/iio/frequency/cf_axi_dds.c`
    * :git+linux:`main:drivers/iio/frequency/cf_axi_adc.h`

  * Documentation:

    * :dokuwiki:`AXI DAC HDL Linux Driver <resources/tools-software/linux-drivers/iio-dds/axi-dac-dds-hdl>`

* Link Layer AXI JESD204B HDL driver

  * Sources:

    * :git+linux:`main:drivers/iio/jesd204/axi_jesd204_rx.c`
    * :git+linux:`main:drivers/iio/jesd204/axi_jesd204_tx.c`

  * Documentation:

    * :dokuwiki:`JESD204B/C Transmit Linux Driver <resources/tools-software/linux-drivers/jesd204/axi_jesd204_tx>`
    * :dokuwiki:`JESD204B/C Receive Linux Driver <resources/tools-software/linux-drivers/jesd204/axi_jesd204_rx>`

* PHY Layer AXI JESD204B GT (Gigabit Transceiver) HDL driver (XILINX/ALTERA-INTEL)

  * Sources:

    * :git+linux:`main:drivers/iio/jesd204/axi_adxcvr.c`

  * Documentation:

    * :dokuwiki:`JESD204B/C AXI_ADXCVR Highspeed Transceivers Linux Driver <resources/tools-software/linux-drivers/jesd204/axi_adxcvr>`

.. Add cfir pfir to docs
