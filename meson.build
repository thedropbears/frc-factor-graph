project('swerve_estimator', ['cpp'],
        default_options: ['warning_level=1', 'cpp_std=c++23',
                          'b_colorout=auto', 'optimization=2', 'b_pie=true'])

if host_machine.system() == 'windows'
  add_project_arguments(
    '-D_USE_MATH_DEFINES',
    '-D_ENABLE_EXTENDED_ALIGNED_STORAGE',
    language: 'cpp'
  )
endif

subdir('semiwrap')

swerve_estimator_sources += files(
  'frc_factor_graph/src/initial_pose.cpp',
  'frc_factor_graph/src/swerve_estimator.cpp',
  'frc_factor_graph/src/main.cpp',
)

cpp = meson.get_compiler('cpp')
libs_path = meson.current_source_dir() + '/gtsam/lib'

swerve_estimator_deps += [
  cpp.find_library('gtsamRelWithDebInfo', dirs: libs_path, static: true, required: true),
  cpp.find_library('metis-gtsamRelWithDebInfo', dirs: libs_path, static: true, required: true),
  cpp.find_library('cephes-gtsamRelWithDebInfo', dirs: libs_path, static: true, required: true),
  declare_dependency(include_directories: [
    'frc_factor_graph/include',
    'gtsam/include',
    ])
]

if host_machine.system() == 'windows'
  swerve_estimator_deps += [
    cpp.find_library('dbghelp', required: true),
  ]
endif

subdir('semiwrap/modules')
