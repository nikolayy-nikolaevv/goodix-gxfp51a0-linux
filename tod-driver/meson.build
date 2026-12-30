project('gxfp51a0-tod', 'c',
  version: '1.0.0',
  default_options: ['c_std=gnu11', 'warning_level=2', 'buildtype=release'],
)

cc = meson.get_compiler('c')
m_dep = cc.find_library('m', required: true)

tod_dep = dependency('libfprint-2-tod-1')
glib_dep = dependency('glib-2.0')
gobject_dep = dependency('gobject-2.0')
gio_dep = dependency('gio-2.0')
gmodule_dep = dependency('gmodule-2.0')
openssl_dep = dependency('openssl')

core_sources = files(
  'gxfp_proto.c',
  'gxfp_pmk.c',
  'gxfp_tls.c',
  'gxfp_image.c',
  'goodix_sift.c',
  'fastbrief/sigfm.c',
)

tod_dir = '/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1'

shared_module('fprint-2-tod-1-gxfp51a0',
  core_sources + files('gxfp51a0_tod.c'),
  c_args: ['-mpopcnt'],
  dependencies: [tod_dep, glib_dep, gobject_dep, gio_dep, gmodule_dep, openssl_dep, m_dep],
  name_prefix: 'lib',
  install: true,
  install_dir: tod_dir,
)

executable('gxfp51a0_test',
  core_sources + files('gxfp51a0_test.c'),
  c_args: ['-mpopcnt'],
  dependencies: [glib_dep, openssl_dep, m_dep],
  install: false,
)
