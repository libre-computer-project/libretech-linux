# _arch is undefined if /usr/lib/rpm/platform/*/macros was not included.
%{!?_arch: %define _arch dummy}
%{!?make: %define make make}
%define makeflags %{?_smp_mflags} ARCH=%{ARCH}

# lc_pkgname (rpmbuild --define): a distribution kernel's own name, e.g. kernel-lc-lts. Our kernel then
# installs beside the distribution's `kernel` instead of replacing it, dnf keeps several (installonlypkg),
# and the glibc `kernel-headers` sub-package is not built (it would replace the distribution's).
Name: %{?lc_pkgname}%{!?lc_pkgname:kernel}
Summary: The Linux Kernel
%if %{defined lc_pkgname}
# A release candidate sorts below its release, as the deb's 7.4.0~rc3 does: rpm's `~` (7.4.0_rc3 sorted above
# 7.4.0, so a host never moved to the release and a repo keeping the newest builds dropped it). Epoch 1 puts
# every build of this scheme above the ones published before it, which had no `~`.
Epoch: 1
Version: %(echo %{KERNELRELEASE} | sed -e 's/-rc/~rc/' -e 's/-/_/g')
%else
Version: %(echo %{KERNELRELEASE} | sed -e 's/-/_/g')
%endif
Release: %{pkg_release}%{?dist}
License: GPL
Group: System Environment/Kernel
# lc_vendor (rpmbuild --define): the vendor of a distribution kernel's build, e.g. Libre Computer -- the vendor
# zypper keeps an installed package with, so the header names who published it
Vendor: %{?lc_vendor}%{!?lc_vendor:The Linux Community}
URL: https://www.kernel.org
Source0: linux.tar.gz
Source1: config
Source2: diff.patch
Provides: kernel-%{KERNELRELEASE}
%if %{defined lc_pkgname}
Provides: installonlypkg(kernel)
# zypper's form of the same (zypp.conf `multiversion = provides:multiversion(kernel)`): an upgrade installs the
# new build beside the running one, and purge-kernels keeps the newest and the running
Provides: multiversion(kernel)
%endif
BuildRequires: bc binutils bison dwarves
BuildRequires: (elfutils-devel or libdw-devel)
BuildRequires: (elfutils-libelf-devel or libelf-devel) flex
BuildRequires: gcc make openssl openssl-devel perl python3 rsync

%description
The Linux Kernel, the operating system core itself

%if %{undefined lc_pkgname}
%package headers
Summary: Header files for the Linux kernel for use by glibc
Group: Development/System
Obsoletes: kernel-headers < %{version}
Provides: kernel-headers = %{version}
%description headers
Kernel-headers includes the C header files that specify the interface
between the Linux kernel and userspace libraries and programs.  The
header files define structures and constants that are needed for
building most standard programs and are also needed for rebuilding the
glibc package.
%endif

%if %{with_devel}
%package devel
Summary: Development package for building kernel modules to match the %{version} kernel
Group: System Environment/Kernel
AutoReqProv: no
%description devel
This package provides kernel headers and makefiles sufficient to build modules
against the %{version} kernel package.
%endif

%if %{with_debuginfo_manual}
%package debuginfo
Summary: Debug information package for the Linux kernel
Group: Development/Debug
AutoReq: 0
AutoProv: 1
%description debuginfo
This package provides debug information for the kernel image and modules from the
%{version} package.
%define install_mod_strip 1
%endif

%if %{with_debuginfo_rpm}
# list of debuginfo-related options taken from distribution kernel.spec
# files
%undefine _include_minidebuginfo
%undefine _find_debuginfo_dwz_opts
%undefine _unique_build_ids
%undefine _unique_debug_names
%undefine _unique_debug_srcs
%undefine _debugsource_packages
%undefine _debuginfo_subpackages

# Preserve .BTF,  .BTF.base and .BTF.inline sections in kernel modules during
# debuginfo stripping. find-debuginfo.sh uses eu-strip which removes
# non-allocated ELF sections like .BTF by default. .BTF.base is required for
# BTF distillation support; without it, module BTF validation fails.
%global with_keep_section %(%{__find_debuginfo} --help 2>&1 | grep -c keep-section)
%if %{with_keep_section}
%global _find_debuginfo_opts -r --keep-section .BTF --keep-section .BTF.base --keep-section .BTF.inline
%else
%global _find_debuginfo_opts -r
%endif

%global _missing_build_ids_terminate_build 1
%global _no_recompute_build_ids 1
%{debug_package}

# later, we make all modules executable so that find-debuginfo.sh strips
# them up. but they don't actually need to be executable, so remove the
# executable bit, taking care to do it _after_ find-debuginfo.sh has run
%define __spec_install_post \
	%{?__debug_package:%{__debug_install_post}} \
	%{__arch_install_post} \
	%{__os_install_post} \
	find %{buildroot}/lib/modules/%{KERNELRELEASE} -name "*.ko" -type f \\\
		| xargs --no-run-if-empty chmod u-x
%else
%define __spec_install_post /usr/lib/rpm/brp-compress || :
%endif
# some (but not all) versions of rpmbuild emit %%debug_package with
# %%install. since we've already emitted it manually, that would cause
# a package redefinition error. ensure that doesn't happen
%define debug_package %{nil}

%prep
%setup -q -n linux
cp %{SOURCE1} .config
patch -p1 < %{SOURCE2}

%build
%{make} %{makeflags} KERNELRELEASE=%{KERNELRELEASE} KBUILD_BUILD_VERSION=%{release}

%install
mkdir -p %{buildroot}/lib/modules/%{KERNELRELEASE}
cp $(%{make} %{makeflags} -s image_name) %{buildroot}/lib/modules/%{KERNELRELEASE}/vmlinuz
# DEPMOD=true makes depmod no-op. We do not package depmod-generated files.
%{make} %{makeflags} INSTALL_MOD_PATH=%{buildroot} %{?install_mod_strip:INSTALL_MOD_STRIP=1} DEPMOD=true modules_install
%if %{undefined lc_pkgname}
%{make} %{makeflags} INSTALL_HDR_PATH=%{buildroot}/usr headers_install
%endif
cp System.map %{buildroot}/lib/modules/%{KERNELRELEASE}
cp .config %{buildroot}/lib/modules/%{KERNELRELEASE}/config
if %{make} %{makeflags} run-command KBUILD_RUN_COMMAND='test -d ${srctree}/arch/${SRCARCH}/boot/dts' 2>/dev/null; then
	%{make} %{makeflags} INSTALL_DTBS_PATH=%{buildroot}/lib/modules/%{KERNELRELEASE}/dtb dtbs_install
fi
ln -fns /usr/src/kernels/%{KERNELRELEASE} %{buildroot}/lib/modules/%{KERNELRELEASE}/build
%if %{with_devel}
%{make} %{makeflags} run-command KBUILD_RUN_COMMAND='${srctree}/scripts/package/install-extmod-build %{buildroot}/usr/src/kernels/%{KERNELRELEASE}'
%endif

{
	echo "/lib/modules/%{KERNELRELEASE}"

	for x in alias alias.bin builtin.alias.bin builtin.bin dep dep.bin \
				devname softdep symbols symbols.bin weakdep; do
		echo "%ghost /lib/modules/%{KERNELRELEASE}/modules.${x}"
	done

	for x in System.map config vmlinuz; do
		echo "%ghost /boot/${x}-%{KERNELRELEASE}"
	done
%if %{defined lc_pkgname}
	# openSUSE's: the image under the name its GRUB scripts read on arm64, and the initrd (%%post)
	echo "%ghost /boot/Image-%{KERNELRELEASE}"
	echo "%ghost /boot/initrd-%{KERNELRELEASE}"
%endif

	if [ -d "%{buildroot}/lib/modules/%{KERNELRELEASE}/dtb" ];then
		find "%{buildroot}/lib/modules/%{KERNELRELEASE}/dtb" -printf "%%%ghost /boot/dtb-%{KERNELRELEASE}/%%P\n"
	fi

	echo "%exclude /lib/modules/%{KERNELRELEASE}/build"
} > %{buildroot}/kernel.list

%if 0%{with_debuginfo_manual}%{with_debuginfo_rpm} > 0
# copying vmlinux directly to the debug directory means it will not get
# stripped (but its source paths will still be collected + fixed up)
mkdir -p %{buildroot}/usr/lib/debug/lib/modules/%{KERNELRELEASE}
cp vmlinux %{buildroot}/usr/lib/debug/lib/modules/%{KERNELRELEASE}
%endif

%if %{with_debuginfo_rpm}
# make modules executable so that find-debuginfo.sh strips them. this
# will be undone later in %%__spec_install_post
find %{buildroot}/lib/modules/%{KERNELRELEASE} -name "*.ko" -type f \
	| xargs --no-run-if-empty chmod u+x
%endif

%if %{with_debuginfo_manual}
echo /usr/lib/debug/lib/modules/%{KERNELRELEASE}/vmlinux > %{buildroot}/debuginfo.list
while read -r mod; do
	mod="${mod%.o}.ko"
	dbg="%{buildroot}/usr/lib/debug/lib/modules/%{KERNELRELEASE}/kernel/${mod}"
	buildid=$("${READELF:-readelf}" -n "${mod}" | sed -n 's@^.*Build ID: \(..\)\(.*\)@\1/\2@p')
	link="%{buildroot}/usr/lib/debug/.build-id/${buildid}.debug"

	mkdir -p "${dbg%/*}" "${link%/*}"
	"${OBJCOPY:-objcopy}" --only-keep-debug "${mod}" "${dbg}"
	ln -sf --relative "${dbg}" "${link}"

	echo "${dbg#%{buildroot}}" >> %{buildroot}/debuginfo.list
	echo "${link#%{buildroot}}" >> %{buildroot}/debuginfo.list
done < modules.order
%endif

%clean
rm -rf %{buildroot}
%if %{with_debuginfo_rpm}
rm -f debugfiles.list debuglinks.list debugsourcefiles.list debugsources.list \
	elfbins.list
%endif

%post
if [ -x /usr/bin/kernel-install ]; then
	/usr/bin/kernel-install add %{KERNELRELEASE} /lib/modules/%{KERNELRELEASE}/vmlinuz
fi
for file in vmlinuz System.map config; do
	# cmp is diffutils, which a minimal system may not have: then copy
	if ! command -v cmp >/dev/null || \
	   ! cmp --silent "/lib/modules/%{KERNELRELEASE}/${file}" "/boot/${file}-%{KERNELRELEASE}"; then
		cp "/lib/modules/%{KERNELRELEASE}/${file}" "/boot/${file}-%{KERNELRELEASE}"
	fi
done
if [ -d "/lib/modules/%{KERNELRELEASE}/dtb" ] && \
   ! diff -rq "/lib/modules/%{KERNELRELEASE}/dtb" "/boot/dtb-%{KERNELRELEASE}" >/dev/null 2>&1; then
	rm -rf "/boot/dtb-%{KERNELRELEASE}"
	cp -r "/lib/modules/%{KERNELRELEASE}/dtb" "/boot/dtb-%{KERNELRELEASE}"
fi
if [ ! -e "/lib/modules/%{KERNELRELEASE}/modules.dep" ]; then
	/usr/sbin/depmod %{KERNELRELEASE}
fi
%if %{defined lc_pkgname}
# openSUSE with GRUB (update-bootloader, no BLS): kernel-install writes no initrd and no menu entry there.
# Its GRUB scripts read /boot/Image-<release> on arm64 (vmlinuz- elsewhere) and /boot/initrd-<release>; the
# initrd is made in %%posttrans, as openSUSE's own kernels make theirs, by suse-module-tools. Only where
# /etc/sysconfig/bootloader names GRUB: on systemd-boot (sdbootutil) kernel-install above already puts the
# kernel and its initrd on the ESP with a BLS entry, and suse-module-tools' initrd step there wants an Image
# under /lib/modules that this package does not ship.
if [ -x /usr/lib/bootloader/bootloader_entry ] && [ -x /usr/lib/module-init-tools/regenerate-initrd-posttrans ] && \
   grep -Eqs '^LOADER_TYPE=["'\'']?grub2(-efi)?["'\'']?[[:space:]]*$' /etc/sysconfig/bootloader; then
	if [ "$(uname -m)" = aarch64 ]; then
		cp "/lib/modules/%{KERNELRELEASE}/vmlinuz" "/boot/Image-%{KERNELRELEASE}"
	fi
	mkdir -p /run/regenerate-initrd
	touch "/run/regenerate-initrd/%{KERNELRELEASE}"
fi

%posttrans
# openSUSE (%%post): the initrd, then the menu entry, and the new kernel as the default boot entry, as
# kernel-install makes it on Fedora (grubby, UPDATEDEFAULT); only where GRUB keeps a saved entry. GRUB
# hosts only, as in %%post.
if [ -x /usr/lib/bootloader/bootloader_entry ] && [ -x /usr/lib/module-init-tools/regenerate-initrd-posttrans ] && \
   grep -Eqs '^LOADER_TYPE=["'\'']?grub2(-efi)?["'\'']?[[:space:]]*$' /etc/sysconfig/bootloader && \
   [ -d "/lib/modules/%{KERNELRELEASE}" ]; then
	/usr/lib/module-init-tools/regenerate-initrd-posttrans
	img=vmlinuz
	[ "$(uname -m)" != aarch64 ] || img=Image
	if [ -e "/boot/initrd-%{KERNELRELEASE}" ]; then
		/usr/lib/bootloader/bootloader_entry add lc "%{KERNELRELEASE}" \
			"$img-%{KERNELRELEASE}" "initrd-%{KERNELRELEASE}"
		cfg=/boot/grub2/grub.cfg
		if [ -x /usr/sbin/grub2-set-default ] && [ -f "$cfg" ] && \
		   grep -qs '^GRUB_DEFAULT=["'\'']*saved' /etc/default/grub; then
			sub=$(sed -n "s/^submenu .*menuentry_id_option '\(gnulinux-advanced-[^']*\)'.*/\1/p" "$cfg" | head -n 1)
			ent=$(sed -n "s/.*menuentry_id_option '\(gnulinux-%{KERNELRELEASE}-advanced-[^']*\)'.*/\1/p" "$cfg" | head -n 1)
			# the entry sits in the "Advanced options" submenu unless GRUB_DISABLE_SUBMENU
			[ -z "$ent" ] || /usr/sbin/grub2-set-default "${sub:+$sub>}$ent"
		fi
	else
		echo "%{name}: no /boot/initrd-%{KERNELRELEASE}; the boot menu is unchanged" >&2
	fi
fi
%endif

%preun
if [ -x /usr/bin/kernel-install ]; then
kernel-install remove %{KERNELRELEASE}
fi
%if %{defined lc_pkgname}

%postun
# openSUSE with GRUB: once this kernel's files are gone (not on an upgrade of the same release), its menu
# entry goes (on systemd-boot, %%preun's kernel-install remove takes the ESP entry)
if [ -x /usr/lib/bootloader/bootloader_entry ] && [ ! -e "/lib/modules/%{KERNELRELEASE}/vmlinuz" ] && \
   grep -Eqs '^LOADER_TYPE=["'\'']?grub2(-efi)?["'\'']?[[:space:]]*$' /etc/sysconfig/bootloader; then
	img=vmlinuz
	[ "$(uname -m)" != aarch64 ] || img=Image
	/usr/lib/bootloader/bootloader_entry remove lc "%{KERNELRELEASE}" \
		"$img-%{KERNELRELEASE}" "initrd-%{KERNELRELEASE}"
fi
%endif

%files -f %{buildroot}/kernel.list
%defattr (-, root, root)
%exclude /kernel.list

%if %{undefined lc_pkgname}
%files headers
%defattr (-, root, root)
/usr/include
%endif

%if %{with_devel}
%files devel
%defattr (-, root, root)
/usr/src/kernels/%{KERNELRELEASE}
/lib/modules/%{KERNELRELEASE}/build
%endif

%if %{with_debuginfo_manual}
%files -f %{buildroot}/debuginfo.list debuginfo
%defattr (-, root, root)
%exclude /debuginfo.list
%endif
