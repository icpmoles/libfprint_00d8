# SIGFM: SIFT-based fingerprint matching for small sensors, built only
# when a driver that needs it is enabled (helper 'sigfm').
libsigfm = static_library('sigfm',
    'sigfm.cpp',
    dependencies: opencv_dep,
    override_options: ['cpp_std=c++17'],
    install: false)
