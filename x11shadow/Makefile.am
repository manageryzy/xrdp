AM_CPPFLAGS = \
  -DXRDP_CFG_PATH=\"${sysconfdir}/xrdp\" \
  -DXRDP_SBIN_PATH=\"${sbindir}\" \
  -DXRDP_SHARE_PATH=\"${datadir}/xrdp\" \
  -DXRDP_PID_PATH=\"${localstatedir}/run\" \
  -I$(top_srcdir)/common \
  $(X_CFLAGS)

module_LTLIBRARIES = \
  libx11shadow.la

libx11shadow_la_SOURCES = \
  x11shadow.c \
  x11shadow.h

libx11shadow_la_LIBADD = \
  $(top_builddir)/common/libcommon.la \
  $(X_LIBS) \
  -lX11 -lXext -lXdamage -lXtst -lXrandr -lXfixes

if !MACOS
libx11shadow_la_LDFLAGS = -avoid-version -module
endif
