.. _RX-System-emulator:

RX System emulator
--------------------

Use the executable ``qemu-system-rx`` to simulate RX target (GDB simulator).
This target emulated following devices.

-  R5F562N8 MCU

   -  On-chip memory (ROM 512KB, RAM 96KB)
   -  Interrupt Control Unit (ICUa)
   -  8Bit Timer x 1CH (TMR0,1)
   -  Compare Match Timer x 2CH (CMT0,1)
   -  Serial Communication Interface x 1CH (SCI0)

-  External memory 16MByte

Example of ``qemu-system-rx`` usage for RX is shown below:

Download ``<u-boot_image_file>`` from
https://osdn.net/users/ysato/pf/qemu/dl/u-boot.bin.gz

Start emulation of rx-virt::
  qemu-system-rx -M gdbsim-r5f562n8 -bios <u-boot_image_file>

Download ``kernel_image_file`` from
https://osdn.net/users/ysato/pf/qemu/dl/zImage

Download ``device_tree_blob`` from
https://osdn.net/users/ysato/pf/qemu/dl/rx-virt.dtb

Start emulation of rx-virt::
  qemu-system-rx -M gdbsim-r5f562n8 \
      -kernel <kernel_image_file> -dtb <device_tree_blob> \
      -append "earlycon"

RX72N machine (``rx72n``)
=========================

The ``rx72n`` machine emulates a Renesas RX72N (R5F572NN) MCU with an RXv3
CPU core, for running bare-metal and RTOS firmware built for the RX72N
(e.g. with the Renesas FIT BSP, ThreadX or FreeRTOS).

CPU (RXv3)
  RXv1 plus the RXv2 and RXv3 additions: two 72-bit accumulators A0/A1
  (MULHI/MULLO/MULLH, MACHI/MACLO/MACLH, MSBHI/MSBLO/MSBLH, EMULA/EMACA/
  EMSBA, MVFACHI/MI/LO/GU, MVTACHI/LO/GU, RACW/RDACW/RACL/RDACL), FSQRT,
  FTOU, UTOF, 3-operand FADD/FSUB/FMUL/XOR, STZ/STNZ with register source,
  MOVLI/MOVCO, the exception table base register EXTB, BFMOV/BFMOVZ,
  SAVE/RSTR with 16 register banks and the double precision FPU (DR0-DR15,
  DPSW, DCMR, DECNT, DEPC and all D* instructions).  The GDB stub exposes
  the extra registers in the ``org.qemu.gdb.rx.v3`` feature.

Memory
  512 KB RAM at 0x0, 512 KB expansion RAM at 0x800000, 8 KB standby RAM at
  0xA4000, 32 KB data flash at 0x100000, 4 MB code flash at 0xFFC00000, the
  option setting memory (MDE/OFS0/OFS1) at 0xFE7F5D00 and the configuration
  area (TSCDR, unique ID) at 0xFE7F7D00.  Unimplemented peripheral
  registers between 0x80000 and 0xFFFFF read as zero and are logged with
  ``-d unimp``.

Peripherals
  - ICU: IR/IER/IPR/DTCER, fast interrupt (FIR), SWINT/SWINT2, group
    interrupts BE0/BL0/BL1/BL2/AL0/AL1/IE0 (as in the RX72N hardware
    manual: BE0/IE0 status bits latch and are cleared through GCRxx, BLn/ALn
    status bits follow the source, all only while enabled in GENxx, and the
    group vectors are level detected), selectable interrupts A and B, IRQ
    pins and NMI
  - SYSTEM: clock generation (the ICLK/PCLKx frequencies are derived from
    SCKCR/SCKCR3/PLLCR and the crystal frequency and drive the timers and
    serial ports), OSCOVFSR, PRCR write protection, MSTPCRx, RSTSR0/1/2,
    software reset (SWRR); RTC, FLASH, BSC and TEMPS registers
  - CMT0..CMT3 (CMI0/1 on vectors 28/29, CMI2/3 through selectable
    interrupt B)
  - SCI0..SCI12 in asynchronous mode, with the 16-byte FIFOs of SCI7..SCI11
  - CAN0..CAN2: 32 mailboxes, normal and FIFO mailbox modes, acceptance
    filtering, test modes, time stamp; each channel is a QEMU CAN bus client
  - ETHERC0/1 + EDMAC0/1 (EINT0/1 in group AL1), each with a PHY on a
    shared MDIO bus; each channel is a QEMU NIC (see Ethernet below)
  - IWDT and WDT (register start and OFS0 auto start, reset or NMI)
  - I/O ports and pin function controller (MPC)
  - E1/E2 debugger virtual console (``charput``/``charget``) at 0x84080

Running firmware
  ``-kernel`` accepts ELF files and Motorola S-record (``.mot``) files.  A
  raw code flash image can be given with ``-bios`` (aligned to the end of
  the address space) or ``-device loader``::

    qemu-system-rx -M rx72n -kernel firmware.elf -nographic

  The first ``-serial`` (stdio with ``-nographic``) is connected to SCI2,
  the USB serial port of the RX72N Envision Kit; use ``sci-console=N`` to
  pick another channel.  Further ``-serial`` options are connected to the
  remaining SCI channels in ascending order.  The debugger console is
  connected to the chardev named by ``dbgcon=<id>``; without it, its
  output goes to the console SCI's chardev.

Endianness
  The RX72N selects the data endianness at reset from OFSM.MDE (0xFE7F5D00,
  MDE[2:0] = 000b big endian, 111b little endian).  Instruction codes and
  their immediates are little endian in both modes; data accesses, the
  vector tables, exception stack frames and the option-setting memory
  words follow the selected endianness.  Peripheral registers keep their
  byte addresses and return their value on full-width accesses in both
  modes.

  ``endian=auto`` (default) takes the endianness from the ELF header, else
  from OFSM.MDE in the loaded image (S-record files of a BSP that sets
  MDE), else little endian.  ``endian=big`` or ``endian=little`` forces it,
  e.g. for a raw ``-bios`` code flash image, which does not contain the
  option-setting memory::

    qemu-system-rx -M rx72n -kernel firmware_be.elf -nographic
    qemu-system-rx -M rx72n,endian=big -bios codeflash_be.bin -nographic

  In big-endian mode the CPU fetches code as 32-bit words in big-endian
  order, so instruction byte A is held at address A ^ 3.  This is the
  layout of the flash, of the code sections of a big-endian RX ELF
  executable and of the Renesas tools' S-record files; images are loaded as
  is.  binutils' default ``elf32-rx-be`` target swaps code back into
  instruction order when it reads the ELF, so build S-record and binary
  images with the non-swapping target::

    rx-elf-objcopy -I elf32-rx-be-ns -O srec --srec-forceS3 fw.elf fw.mot
    rx-elf-objcopy -I elf32-rx-be-ns -O binary --gap-fill 0xff \
        -R '.ofs*' fw.elf codeflash_be.bin

  The GDB stub sends registers in the selected endianness, which matches
  what ``rx-elf-gdb`` derives from the ELF.  The remote protocol does not
  carry the endianness, so without an ELF (e.g. debugging an S-record
  image) use ``set endian big`` in GDB before ``target remote``.

CAN
  ``can0``/``can1``/``can2=<ifname>`` connect a channel to a host SocketCAN
  interface; a missing interface is created as a virtual CAN (vcan)
  interface when QEMU has the permission to do so::

    qemu-system-rx -M rx72n,can0=vcan0,can1=vcan1 -kernel fw.elf -nographic
    candump vcan0
    cansend vcan0 123#11223344

  Alternatively ``canbus0``/``canbus1``/``canbus2=<id>`` attach a channel to
  a ``can-bus`` object, e.g. to connect two channels with each other or to
  use ``can-host-socketcan`` explicitly.

  The emulated bus never produces errors by itself; bus errors are injected
  at run time with ``qom-set`` (HMP or QMP) on ``/machine/mcu/canN``:
  ``tec`` / ``rec`` set the error counters, ``inject-error`` takes
  ``stuff``, ``form``, ``ack``, ``crc``, ``bit0``, ``bit1``,
  ``ack-delimiter`` (transmit side, TEC += 8) or ``rx-<type>`` (receive
  side, REC += 1), and ``ack-errors=true`` makes every transmission fail
  with an ACK error and be retried.  Error warning / passive / bus off,
  EIFR, ECSR, STR.EPST/BOST, the ERS interrupt and the CTLR.BOM / RBOC bus
  off recovery modes follow the hardware; ``error-state`` reads back the
  current state::

    (qemu) qom-set /machine/mcu/can0 ack-errors true
    (qemu) qom-get /machine/mcu/can0 error-state
    "passive"

Ethernet
  Both Ethernet channels (ETHERC0 + EDMAC0 at 0xC0100 / 0xC0000, ETHERC1 +
  EDMAC1 at 0xC0300 / 0xC0200) are NICs of model ``rx-ether``, bound to
  network backends in order: the first ``-nic`` (or ``-net nic``, or the
  default user network when no network option is given) to ETHER0, the
  second to ETHER1.  A channel without a backend has its link down.  With
  the user network (libslirp) everything runs in user space; the host is
  10.0.2.2 for the guest, and ``hostfwd`` makes guest servers reachable::

    qemu-system-rx -M rx72n,endian=big -kernel fw.elf -nographic \
        -nic user,hostfwd=tcp:127.0.0.1:1337-:1337 \
        -nic user,net=10.0.3.0/24

  The model covers what the Renesas FIT driver r_ether_rx uses: the
  EDMAC descriptor rings (16/32/64 byte descriptors, frames split over
  several descriptors, descriptor words little endian with EDMR.DE = 1 and
  big endian with EDMR.DE = 0), EESR/EESIPR, the RR/TR triggers, the
  ETHERC MAC address, broadcast, multicast and promiscuous filters,
  ECSR.LCHNG/ECSIPR, PSR.LMON (ETn_LINKSTA, active low by default) and the
  bit-banged MII management interface (PIR).  Frames are exchanged without
  FCS; short received frames are padded to 60 bytes.  While no receive
  descriptor is free, frames stay queued in QEMU (EESR.RDE, EDRRR.RR
  cleared) until the driver sets EDRRR.RR again.

  The PHYs (MII management addresses 0 and 1, the channel number) have the
  identifiers of the Micrel KSZ8041NL of the RX72N Envision Kit and share
  one MDIO bus, so a management frame clocked out through either PIR
  reaches both.  A PHY reset or auto-negotiation restart takes the link
  down; auto-negotiation completes after ``an-delay-ms`` (default 100 ms
  of virtual time) with a 100 Mbit/s full duplex partner if the backend
  link is up.  ``set_link rx-ether.0 off|on`` in the monitor pulls the
  cable.  Trace events: ``rx_ether_*``.

External interrupt sources
  Pins and sources without a device model can be driven from the host with
  ``qom-set`` on ``/machine/mcu/icu``: ``irq-pins`` (IRQ0..15 pin levels as
  a bit mask, high = inactive), ``nmi-pin`` (NMI pin level),
  ``pulse-peria`` / ``pulse-perib`` (pulse a selectable interrupt A / B
  source by its source number).

Module stop
  The registers of CMT, SCI, CAN and ETHERC/EDMAC modules in module stop
  state (MSTPCRx bit set, the reset default) do not respond: accesses read as zero and are
  logged with ``-d unimp``.  ``mstp=off`` maps them unconditionally.

Double precision FPU and the GNURX toolchain
  The DFPU follows the *RX Family RXv3 Instruction Set Architecture User's
  Manual* (R01US0316EJ0100): DMOV.D stores the displacement divided by 8,
  and DCMPUN sets DCMR.RES = 1 for unordered operands (MVFDR copies RES to
  PSW.Z).  The GNURX 14.2 toolchain disagrees on both: binutils 2.44
  encodes DMOV.D displacements divided by 4, and gcc's ``cbranchdf4``
  pattern branches with BNZ after DCMPUN for UNORDERED (so ``isnan()`` and
  newlib's ``printf("%f")`` print "nan" for every number).  Firmware built
  with that toolchain that uses doubles in memory or NaN checks therefore
  misbehaves on real silicon as well as on this model.  ``gnurx-dfpu-compat
  =on`` makes the model follow the toolchain instead, to run such firmware
  anyway.

Other machine options
  ``xtal=<hz>`` main oscillator frequency (default 16 MHz),
  ``watchdog=off`` makes the watchdogs accept refreshes but never expire,
  ``mstp=off`` disables module stop gating, ``endian=auto|little|big``
  selects the data endianness (see above).
