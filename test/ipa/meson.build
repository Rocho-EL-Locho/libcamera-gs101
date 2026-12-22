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
    foreach name : ['flash_meter', 'gaf_pd', 'tet_filter']
        exe = executable(name, [name + '.cpp',
                                '../../src/ipa/softisp/algorithms' / name + '.cpp'],
                         dependencies : [libcamera_private, libipa_dep],
                         link_with : [test_libraries],
                         include_directories : [test_includes_internal])
        test(name, exe, suite : 'ipa')
    endforeach
endif
