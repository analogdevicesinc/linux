.. SPDX-License-Identifier: GPL-2.0

====================
Vmemmap optimization
====================

The ``struct page`` structures are used to describe physical base page frames.
By default, there is a one-to-one mapping from a page frame to its corresponding
``struct page``. See Documentation/mm/memory-model.rst for how the memory
models define this mapping.

When the sparse vmemmap (``CONFIG_SPARSEMEM_VMEMMAP``) is used, the ``struct
page`` structures are arranged in a virtually contiguous array indexed by the
page frame number; this array is the vmemmap. Vmemmap optimization reduces the
memory used by this array: when several ``struct page`` structures describe
pages whose metadata is identical, the corresponding vmemmap entries can share
a single backing page instead of keeping a private copy for each of them. It
only applies to the sparse vmemmap, because it works by remapping the physical
pages backing the virtual array.

This document describes the common vmemmap optimization framework. It currently
covers hugepage vmemmap optimization (HVO), the only implemented optimization
family.

Hugepage Vmemmap Optimization (HVO)
===================================

When huge pages, or large compound pages, are used, they consist of multiple
base-page-sized pages. For each base page, there is a corresponding
``struct page``. However, only a few ``struct page`` structures contain unique
information about the huge page.

For the remaining tail ``struct page`` structures, the information that must be
preserved is limited to fields such as ``->compound_info`` and ``->flags``. The
former identifies the head page, while the latter carries information such as
the zone/node. For huge pages of the same order in the same zone, these tail
``struct page`` structures can be initialized identically.

To save memory, HVO remaps redundant tail vmemmap entries for huge pages to a
shared backing page. This optimization is referred to as Hugepage Vmemmap
Optimization (HVO).

HVO does not change the layout or contents of the huge page itself. It only
changes the physical pages backing the vmemmap area that describes the huge
page. The virtual addresses of the tail ``struct page`` objects still exist,
but they are backed by a shared page.

The optimization is only applied when the size of ``struct page`` is a power of
two. In this case, ``compound_head()`` can derive the head page from a tail page
using ``->compound_info`` and the tail page address. This allows us to remap the
tail pages of the vmemmap to a shared page.

The first vmemmap page of an optimized huge page stays private and writable.
It contains the ``struct page`` structures that hold the unique information
about the huge page. The remaining vmemmap pages describe tail pages only and
can be replaced by the shared page.

The shared page is mapped writable by the runtime remapping path. A lockless
get of a page reference can read a non-zero refcount before the remap and
attempt its atomic update after it. The refcount of a tail page is zero, so the
update fails without changing the page. Nothing else may write to the shared
page: it is shared by all huge pages of the same size in the zone, and a stray
write would corrupt all of them.

Mappings created by the section-based interface are read-only, to catch
illegal writes. For pages optimized at boot, nothing can do a lockless get on
them before they are handed to the huge page allocator.

Before optimization
-------------------

Let's take a system with a 2 MB huge page, a base page size of 4 KB, and a
64-byte ``struct page`` as an example. The 512 ``struct page`` structures for
the huge page occupy eight base pages of vmemmap. In the diagrams below, pages
0 to 7 in the vmemmap column are the base pages backing the vmemmap area, not
the base pages that form the huge page. Here is how things look before
optimization::

 2 MB huge page                 vmemmap pages (8 pages)      backing pages (8 pages)
 +-----------+ ---virt_to_page---> +-----------+   mapping to   +-----------+
 |           |                     |     0     | -------------> |     0     |
 |           |                     +-----------+                +-----------+
 |           |                     |     1     | -------------> |     1     |
 |           |                     +-----------+                +-----------+
 |           |                     |     2     | -------------> |     2     |
 |           |                     +-----------+                +-----------+
 |           |                     |     3     | -------------> |     3     |
 |           |                     +-----------+                +-----------+
 |           |                     |     4     | -------------> |     4     |
 |           |                     +-----------+                +-----------+
 |           |                     |     5     | -------------> |     5     |
 |           |                     +-----------+                +-----------+
 |           |                     |     6     | -------------> |     6     |
 |           |                     +-----------+                +-----------+
 |           |                     |     7     | -------------> |     7     |
 |           |                     +-----------+                +-----------+
 |           |
 |           |
 |           |
 +-----------+

After optimization
------------------

We remap the tail pages (page 1 to page 7) of the vmemmap to a shared page for
that zone and huge page order.

Here is how things look after remapping::

 2 MB huge page                 vmemmap pages (8 pages)      private backing page
 +-----------+ ---virt_to_page---> +-----------+   mapping to   +-----------+
 |           |                     |     0     | -------------> |     0     |
 |           |                     +-----------+       RW       +-----------+
 |           |                     |     1     | ------┐
 |           |                     +-----------+       |
 |           |                     |     2     | ------┼
 |           |                     +-----------+       |
 |           |                     |     3     | ------┼        +----------------------+
 |           |                     +-----------+       |  RO    | A single page shared |
 |           |                     |     4     | ------┼------> | by same-zone huge    |
 |           |                     +-----------+       |        | pages of the same    |
 |           |                     |     5     | ------┼        | order.               |
 |           |                     +-----------+       |        +----------------------+
 |           |                     |     6     | ------┼
 |           |                     +-----------+       |
 |           |                     |     7     | ------┘
 |           |                     +-----------+
 |           |
 |           |
 |           |
 +-----------+

The diagram shows a section-based mapping, where the shared page is read-only.
The runtime remapping path maps the shared page writable instead, as described
above.

Optimization threshold
----------------------

HVO must keep one vmemmap page private and writable for each optimized huge
page. A huge page is therefore potentially optimizable only when its ``struct
page`` array occupies at least two base pages of vmemmap space. If the whole
array fits in one vmemmap page, there is no extra vmemmap page that HVO can
remap. The kernel expresses this threshold as
``VMEMMAP_OPTIMIZATION_MIN_ORDER``.

The threshold depends on the base page size and ``struct page`` size. In the
4 KB base-page and 64-byte ``struct page`` example above, one vmemmap page
contains 64 ``struct page`` structures and describes 64 base pages, or 256 KB
of memory. The first size at which HVO can remap any vmemmap backing page is
therefore 128 base pages, or 512 KB, because the corresponding ``struct page``
array occupies two 4 KB vmemmap pages.

For huge pages above this threshold, the memory saved is roughly the number of
vmemmap pages used by the ``struct page`` array minus the one private page. In
the 2 MB example above, the 512 ``struct page`` structures occupy eight 4 KB
vmemmap pages, so HVO can remap seven vmemmap backing pages to the shared page.

Whether such a huge page is actually optimized also depends on kernel
configuration, architecture support, runtime enablement, and whether the
vmemmap backing pages can be safely remapped.

Restoring vmemmap
-----------------

When an HVO-optimized huge page is returned to the buddy allocator, the full
vmemmap coverage has to be restored because the individual base pages may later
be used independently. This restoration requires allocating vmemmap backing
pages again, so HVO trades memory savings for additional work on some huge page
allocation and free paths.

HVO interfaces
--------------

HVO has two interfaces. They differ in when the vmemmap is remapped: while the
vmemmap is being populated, or at runtime on an existing folio. Both interfaces
establish the state reported by ``folio_test_vmemmap_optimized()``.

Section-based vmemmap optimization
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Section-based optimization decides whether a memory section is optimizable
before its vmemmap is populated. The compound page order is recorded in
``struct mem_section`` (``compound_page_order``) and set with
``section_set_compound_order_range()``.

Subsequent vmemmap population then maps the optimizable tail entries to the
per-zone shared page, so no private metadata is allocated for them.

Folio-based vmemmap optimization
~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

Folio-based optimization remaps the vmemmap of an existing folio at runtime.

* ``vmemmap_optimize_folio()`` remaps the tail vmemmap entries of a folio to
  the shared page and returns the displaced backing pages to the caller for
  freeing.
* ``vmemmap_free_page_list()`` frees the vmemmap backing pages returned by
  ``vmemmap_optimize_folio()``.
* ``vmemmap_restore_folio()`` allocates private backing pages and remaps the
  shared tail entries back.
* ``vmemmap_pteify_folio()`` converts PMD mappings covering the folio's vmemmap
  into PTE mappings before a remap.

Remap operations are serialized with ``vmemmap_remap_rwsem``. The locking
and deferred TLB flush rules differ between the interfaces:

* ``vmemmap_pteify_folio()`` requires the write lock. With
  ``VMEMMAP_DEFER_TLB_FLUSH``, the caller must flush the TLB after all
  pteify operations are complete and before any remapping starts, while
  still holding the write lock.

* ``vmemmap_optimize_folio()`` requires the lock to be held, either for
  read or write. With ``VMEMMAP_DEFER_TLB_FLUSH``, the lock must remain
  held until the TLB is flushed after the last optimize operation.

* ``vmemmap_restore_folio()`` takes the lock internally for read. With
  ``VMEMMAP_DEFER_TLB_FLUSH``, the caller must flush the TLB after all
  restore operations are complete, without holding the lock.

Code outside the vmemmap optimization code that modifies the ``struct page``
contents of a frozen folio with a zero refcount must serialize with these remaps
as well. It must hold ``vmemmap_remap_rwsem`` for write, for example with
``guard(vmemmap_remap)()``. ``vmemmap_optimize_folio()`` copies the vmemmap
page containing the head ``struct page`` of a folio whose refcount is zero, so
an unsynchronized write could be lost.

Architecture support
--------------------

An architecture enables HVO by:

* Using the ``SPARSEMEM_VMEMMAP`` memory model. HVO requires the virtually
  mapped memmap because it remaps vmemmap pages.
* Selecting ``ARCH_WANT_OPTIMIZE_HUGETLB_VMEMMAP`` to enable HVO for HugeTLB,
  and/or ``ARCH_WANT_OPTIMIZE_DAX_VMEMMAP`` to enable it for ZONE_DEVICE
  memory. These opt-ins enable ``CONFIG_VMEMMAP_OPTIMIZATION``, which provides
  the generic vmemmap remapping code.
* Implementing ``vmemmap_populate()`` on top of the generic
  ``vmemmap_populate_basepages()`` and ``vmemmap_populate_hugepages()``
  helpers.
* Calling ``section_vmemmap_optimization_disable()`` from a custom
  ``vmemmap_populate()`` path that cannot populate optimizable sections.
* Placing the vmemmap base so that ``pfn_to_page(0)`` is aligned to
  ``MAX_FOLIO_VMEMMAP_ALIGN``. Architectures that choose the vmemmap virtual
  address themselves can use ``MAX_FOLIO_VMEMMAP_ALIGN`` to align it.

Section-based optimization has no special hardware requirement. It installs
the vmemmap PTEs while the vmemmap is being populated, before the section is
exposed to concurrent access.

Folio-based optimization replaces a valid vmemmap page-table entry with another
valid entry at runtime, while the vmemmap may be accessed concurrently. The
hardware must allow such a direct replacement, including a changed output
address, without a break-before-make sequence. Architectures that require a
break-before-make sequence for such changes cannot use the folio-based interface,
because the vmemmap cannot be made temporarily invalid while it is in use.

Consequently, ``ARCH_WANT_OPTIMIZE_HUGETLB_VMEMMAP`` requires the direct
replacement capability, because HugeTLB uses the folio-based interface at
runtime. ``ARCH_WANT_OPTIMIZE_DAX_VMEMMAP`` only uses the section-based
interface and does not require it.

Reference
---------

.. kernel-doc:: mm/vmemmap-optimization.c
.. kernel-doc:: include/linux/vmemmap-optimization.h
