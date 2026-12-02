.. _mainline:

ADI Linux version support
=========================

Mainline Linux versions
-----------------------

There are three types of Linux kernel releases:

- Major releases (e.g. 6.0, 6.1, 6.2)
- Long-term support (LTS) releases (e.g. 6.1, 6.6, 6.12)
- Stable releases (e.g. 6.12.0, 6.12.1, ..., 6.12.66)

Additionally, the Civil Infrastructure Platform (CIP) continues to maintain LTS
releases once mainline support ends. [#cip]_ This is done to meet industrial grade
requirements.

Greg Kroah-Hartman, who maintains the stable and LTS releases, recommends that
devices relying on out-of-tree changes, like most embedded devices, use the
latest LTS release, since older LTS releases receive fewer security fixes and
less community support. [#what-stable]_

The latest releases are listed on kernel.org_. The `Linux kernel version
history`_ article on Wikipedia provides helpful diagrams for understanding the
various Linux kernel releases. For example, the following diagram shows all
6.x.y releases:

.. image:: https://upload.wikimedia.org/wikipedia/en/timeline/lvyrl827fc6uxw4suwwhibdlw8l0f7x.png

.. _kernel.org: https://www.kernel.org/
.. _Linux kernel version history: https://en.wikipedia.org/wiki/Linux_kernel_version_history

ADI support
-----------

All of our changes are intended to be eventually applied upstream in the
mainline Linux kernel. That process can take some time. Therefore some changes
are maintained in our tree on GitHub.

We follow a similar approach to that taken by mainline. We aim to maintain our
changes on top of the latest LTS release and update those changes with every
new LTS release. That process makes it easier to upstream those changes into
the mainline kernel.

We can also apply those changes to older LTS releases by backporting changes,
but that is not done automatically given the burden of supporting multiple LTS
versions.

CVE
---

We address upstream CVEs by applying our changes onto the latest stable
releases, which include fixes. Only CVEs targeting our changes will be applied
in our tree.

Mainline
^^^^^^^^

On February 13, 2024 kernel.org was added as a CVE Numbering Authority, giving
the Linux development community more control over how CVEs are issued.
[#cna-announcement]_ Greg Kroah-Hartman provided context to that announcement
in his blog post, `Linux is a CNA`_, and it was covered by LWN in `A turning
point for CVE numbers`_.

.. pull-quote::

    Nobody who relies on backporting fixes to a non-mainline kernel will be able
    to keep up with this CVE stream. Any company that is using CVE numbers to
    select kernel patches is going to have to rethink its processes.

    ... distributors will simply fall back on shipping the stable kernel updates
    which, almost by definition, will contain fixes for every known CVE number.

.. _Linux is a CNA: http://www.kroah.com/log/blog/2024/02/13/linux-is-a-cna/
.. _A turning point for CVE numbers: https://lwn.net/Articles/961978/

CVEs for the Linux kernel are announced on the `linux-cve-announce mailing
list`_ and stored in the `security/vulns git repository`_, along with a set of
scripts to parse the data.

.. _linux-cve-announce mailing list: https://lore.kernel.org/linux-cve-announce/
.. _security/vulns git repository: https://git.kernel.org/pub/scm/linux/security/vulns.git/

----

.. [#cip] https://wiki.linuxfoundation.org/civilinfrastructureplatform/cipkernelmaintenance
.. [#what-stable] http://www.kroah.com/log/blog/2018/08/24/what-stable-kernel-should-i-use/
.. [#cna-announcement] https://www.cve.org/Media/News/item/news/2024/02/13/kernel-org-Added-as-CNA
