# SPDX-License-Identifier: CC0-1.0

subdir('libipa')

ipa_test = [
    {'name': 'ipa_module_test', 'sources': ['ipa_module_test.cpp']},
    {'name': 'ipa_interface_test', 'sources': ['ipa_interface_test.cpp']},
]

foreach test : ipa_test
    exe = executable(test['name'], test['sources'],
                     dependencies : [libcamera_private, libipa_dep],
                     link_with : [test_libraries],
                     include_directories : [test_includes_internal])

    test(test['name'], exe, suite : 'ipa')
endforeach

if pipelines.contains('simple')
    # Parts of the soft ISP IPA without a dependency on its context
    foreach name : ['flash_meter', 'flicker', 'gaf_pd', 'tet_filter']
        exe = executable(name, [name + '.cpp',
                                '../../src/ipa/softisp/algorithms' / name + '.cpp'],
                         dependencies : [libcamera_private, libipa_dep],
                         link_with : [test_libraries],
                         include_directories : [test_includes_internal])
        test(name, exe, suite : 'ipa')
    endforeach

    # The place to focus at
    exe = executable('metering_region', ['metering_region.cpp',
                                         '../../src/ipa/softisp/algorithms/af.cpp',
                                         '../../src/ipa/softisp/algorithms/gaf_pd.cpp',
                                         '../../src/ipa/softisp/algorithms/metering_region.cpp',
                                         '../../src/ipa/softisp/algorithms/pdaf_client.cpp'],
                     dependencies : [libcamera_private, libipa_dep],
                     link_with : [test_libraries],
                     include_directories : [test_includes_internal,
                                            include_directories('../../src/ipa',
                                                                '../../src/ipa/softisp')])
    test('metering_region', exe, suite : 'ipa')

    # The exposure control with a stand-in for its service
    exe = executable('gcam_ae', ['gcam_ae.cpp',
                                 '../../src/ipa/softisp/algorithms/agc.cpp',
                                 '../../src/ipa/softisp/algorithms/flicker.cpp',
                                 '../../src/ipa/softisp/algorithms/gcam_ae.cpp',
                                 '../../src/ipa/softisp/algorithms/metering_region.cpp'],
                     dependencies : [libcamera_private, libipa_dep],
                     link_with : [test_libraries],
                     include_directories : [test_includes_internal,
                                            include_directories('../../src/ipa',
                                                                '../../src/ipa/softisp')])
    test('gcam_ae', exe, suite : 'ipa')
endif
