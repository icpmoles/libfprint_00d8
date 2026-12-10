if install_autosuspend_hwdb
    # This file has to be updated using
    # meson compile -C <builddir> sync-udev-hwdb
    # Note that the unsupported device list needs to be manually synced from
    # the wiki. See comment in libfprint/fprint-list-uev-hwdb.c

    install_data('autosuspend.hwdb',
        rename: '60-autosuspend-@0@.hwdb'.format(versioned_libname),
        install_dir: udev_hwdb_dir,
    )
endif

if install_reader_placement
    custom_target('reader-placement',
        input: 'generate-reader-placement.py',
        output: ['70-libfprint-reader-placement.rules', '60-fingerprint-reader.hwdb'],
        command: [find_program('python3', native: true), '@INPUT@', '@OUTPUT0@', '@OUTPUT1@'],
        install: true,
        install_dir: [udev_rules_dir, udev_hwdb_dir],
    )
endif
