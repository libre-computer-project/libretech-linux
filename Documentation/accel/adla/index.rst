.. SPDX-License-Identifier: GPL-2.0-only

====================================
 accel/adla Amlogic neural engine
====================================

The adla driver supports the Amlogic Deep Learning Accelerator (ADLA) in the
A9 family. A job is either a few words for the command parser, which compute
nothing, or one layer of a neural network.

Device node and access
======================

The engine is one node, ``/dev/accel/accelN``. The driver needs no privilege
beyond access to that node. The module parameters and the files in debugfs are
for root only. Layers are refused until root sets the parameter ``layers``.

Address spaces
==============

The hardware has one page table base register and no address space IDs, so it
has one address space at a time. The driver gives each open file a page table
of its own, runs one job at a time, and before each job loads the table of its
file and empties the TLB. A job can therefore reach only the buffers of its own
file, the command ring, and one dummy page.

The hardware does not stop an access to an unmapped address. It raises an
interrupt and sends the access to a default page, which is physical page 0
after a reset. The driver sets it to the dummy page, and each file has its own.

This holds only as long as a job cannot write the registers of the MMU. The
driver checks every command word for that reason. An opcode may be allowed only
when it is known which registers it can reach.

Buffers are zeroed when they are allocated. The engine has a window to on-chip
SRAM that would be shared between jobs. The driver leaves it closed.

Layers
======

User space passes the registers of the compute units that a layer uses, and a
list of buffers. The driver copies the registers, checks them and writes all
command words itself. The job holds the buffers until it has ended.

Every address in the registers is an engine address and must lie in a buffer of
the list. The page table has no read-only entries, so a job that can write
anywhere in its address space could change its own commands after the check.
Only the write unit writes to memory. The driver computes the last byte that it
reaches, which must be in the same buffer as the first, and refuses all modes
for which it cannot do that. The units that only read can go past the end of a
buffer, but not out of the address space of the file. For that reason a buffer
that is freed while a job of the same file runs keeps its memory until the job
has ended.

The driver also refuses a layer whose numbers do not fit together. Without this
check the units would wait for each other until the job times out. It looks at:

* the size of the data that each unit gets from the one before it, and strides
  and kernels of size zero;
* the whole area that each unit reads, which must lie in one buffer of the list;
* the units of the convolution buffer: the input must fit into those it asks
  for, and weights need others.

All layers have a convolution, and then a depthwise convolution or pooling.
Other operations, compressed data and 16-bit data are refused until they get a
check. The program ``adla-net -x refuse`` tries one layer for each rule.

The on-chip buffers keep their content after a layer, because the next layer may
use it. The driver clears them before it runs a layer of another file.

``layers`` is off by default because three things are taken from the register
description and have not been tried on hardware: that no other unit writes to
memory, that the write unit takes the size of the output from its own registers
only, and that clearing the on-chip buffers works.

When a job goes wrong
=====================

=================  ==========================================================
Event              What the driver does
=================  ==========================================================
Error interrupt,   The fence gets -EIO. The engine is reset and the next job
unmapped address   starts.
No end after 1 s   The same, with -ETIMEDOUT, or -EIO if a register shows an
                   error whose interrupt was not seen.
End not seen       If the job turns out to have ended after 1 s, it counts as
                   done. This is a fault of the driver or the hardware. The
                   debugfs file lost_irqs has the number of such jobs.
Reset fails        The power domain is switched off and on. If that fails
                   too, later jobs get -EIO.
File closed        A running job goes on to its end or its timeout. Jobs of
                   the file that have not started get -ESRCH.
Driver unbound     The engine is reset. The running job gets -ECANCELED and
                   the others -ESRCH. The file stays open, and every ioctl
                   returns -ENODEV.
=================  ==========================================================

DRM_IOCTL_ADLA_JOB_STATE returns the registers of the engine as they were when
the latest job of the same file ended.
